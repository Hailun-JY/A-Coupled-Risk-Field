"""Assemble measured HighD/NGSIM interaction windows for the v13 evolution study."""

import argparse
import json
from functools import lru_cache
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.io import savemat
from scipy.signal import savgol_coeffs, savgol_filter
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import maximum_bipartite_matching
from scipy.spatial import cKDTree


TIME = np.arange(-10, 61, dtype=float) / 10
AT = np.flatnonzero(TIME == 0)[0]
CORE = (TIME >= 0) & (TIME <= 2.6)
PAST = (TIME >= -0.6) & (TIME <= 0)
PRE_BRAKE = (TIME >= -0.5) & (TIME <= 0)
LATE_BRAKE = (TIME >= 0.3) & (TIME <= 2.6)
NEAR_M = 1.0
MAX_NEIGHBOR_M = 110.0
HISTORY_S = 0.60
SG_POLY = 3
BEFORE_MOVE_S = 0.20
STATE = ["x_center_m", "y_center_m", "vx_mps", "vy_mps", "yaw_rad", "length_m", "width_m",
         "ax_mps2", "ay_mps2", "lane_id"]
SIGNALS = ["axial_box_clearance_m", "rotated_box_clearance_m", "longitudinal_net_gap_m",
           "lateral_net_gap_m", "longitudinal_closing_mps", "lateral_closing_mps",
           "longitudinal_closing_accel_mps2"]
HIGH_FIELDS = ["frame", "id", "x", "y", "width", "height", "xVelocity", "yVelocity",
               "xAcceleration", "yAcceleration", "laneId"]
NG_COLUMNS = [0, 3, 4, 5, 8, 9, 11, 12, 13]
NG_FIELDS = ["id", "clock", "local_x", "local_y", "length", "width", "speed", "acceleration", "lane"]


def source_tracks(dataset, path):
    if dataset == "highd":
        df = pd.read_csv(path, usecols=HIGH_FIELDS)
        meta = pd.read_csv(path.with_name(path.name.replace("_tracks.csv", "_recordingMeta.csv"))).iloc[0]
        fps = float(meta.frameRate)
        read = len(df)
        df = df.dropna(subset=HIGH_FIELDS)
        invalid = read - len(df)
        df = pd.DataFrame({
            "id": df.id, "tick": df.frame - 1, "x": df.x + 0.5 * df.width,
            "y": df.y + 0.5 * df.height, "length": df.width, "width": df.height,
            "vx": df.xVelocity, "vy": df.yVelocity, "ax": df.xAcceleration, "ay": df.yAcceleration,
            "lane": df.laneId,
        })
        origin = None
    else:
        df = pd.read_csv(path, sep=r"\s+", header=None, usecols=NG_COLUMNS, names=NG_FIELDS)
        read = len(df)
        df = df.dropna(subset=NG_FIELDS)
        invalid = read - len(df)
        fps = 10.0
        origin = int(df.clock.min())
        clock = df.clock.to_numpy(dtype=np.int64) - origin
        if np.any(clock % 100):
            raise ValueError(f"Unexpected non-10-Hz timestamp in {path}")
        unit = 0.3048
        df = pd.DataFrame({
            "id": df.id, "tick": clock // 100, "x": unit * df.local_y,
            "y": -unit * df.local_x, "length": unit * df.length, "width": unit * df.width,
            "vx": unit * df.speed, "vy": np.nan, "ax": unit * df.acceleration,
            "ay": np.nan, "lane": df.lane,
        })
    valid_size = (df.length > 0) & (df.width > 0)
    invalid += int((~valid_size).sum())
    df = df.loc[valid_size]
    distinct = df.drop_duplicates()
    duplicates = len(df) - len(distinct)
    conflicts = distinct.duplicated(["id", "tick"], keep=False)
    n_conflicts = distinct.loc[conflicts, ["id", "tick"]].drop_duplicates().shape[0]
    df = distinct.loc[~conflicts].copy()
    df["id"] = df.id.astype(np.int64)
    df["tick"] = df.tick.astype(np.int64)
    audit = {
        "n_input_rows": read, "n_invalid_or_empty_rows": invalid, "n_exact_duplicates": duplicates,
        "n_conflicting_vehicle_frames": n_conflicts, "n_valid_frames": len(df),
        "clock_origin_native_ms": origin, "frame_rate_hz": fps,
    }
    return df, fps, audit


def segment_slices(frames):
    return np.split(np.arange(len(frames)), np.flatnonzero(np.diff(frames) != 1) + 1)


@lru_cache
def slope_weights(n, fps):
    return savgol_coeffs(n, 1, deriv=1, delta=1 / fps, pos=n - 1, use="dot")


def trailing_lateral(y, fps):
    # Match the prior MATLAB protocol: 3+ past frames in a window up to 0.60 s.
    count = int(round(HISTORY_S * fps)) + 1
    out = np.full(len(y), np.nan)
    for n in range(3, min(len(y) + 1, count)):
        out[n - 1] = y[:n] @ slope_weights(n, fps)
    if len(y) >= count:
        values = np.lib.stride_tricks.sliding_window_view(y, count)
        out[count - 1:] = values @ slope_weights(count, fps)
    out[np.abs(out) > 4] = np.nan
    return out


def yaw_from_speed(vx, vy):
    angle = np.arctan2(vy, vx)
    still = np.hypot(vx, vy) < 0.25
    angle[still] = np.pi * (vx[still] < 0)
    return angle


def model_state(source, xy, vel, accel, is_ngsim):
    heading = yaw_from_speed(vel[:, 0], vel[:, 1])
    center = xy.copy()
    if is_ngsim:
        center[:, 0] -= 0.5 * source[:, 2] * np.cos(heading)
        center[:, 1] -= 0.5 * source[:, 2] * np.sin(heading)
    return np.column_stack([center, vel, heading, source[:, 2:4], accel, source[:, -1]])


class Track:
    def __init__(self, table, fps, is_ngsim, window):
        self.frames = table.index.to_numpy(dtype=np.int64)
        self.fps = fps
        self.is_ngsim = is_ngsim
        source = table[["x", "y", "length", "width", "vx", "vy", "ax", "ay", "lane"]].to_numpy(copy=True)
        self.xy = source[:, :2].copy()
        velocity = source[:, 4:6].copy()
        acceleration = source[:, 6:8].copy()
        self.full_fit = np.ones(len(source), bool)
        smooth_xy = self.xy.copy()
        smooth_v = velocity.copy()
        smooth_a = acceleration.copy()
        if is_ngsim:
            self.full_fit[:] = False
            for part in segment_slices(self.frames):
                velocity[part, 1] = trailing_lateral(self.xy[part, 1], fps)
                n = min(window, len(part) if len(part) % 2 else len(part) - 1)
                if n < 5:
                    smooth_v[part, 1] = velocity[part, 1]
                    continue
                smooth_xy[part] = savgol_filter(self.xy[part], n, SG_POLY, axis=0, mode="interp")
                smooth_v[part] = savgol_filter(self.xy[part], n, SG_POLY, deriv=1, delta=1/fps, axis=0, mode="interp")
                smooth_a[part] = savgol_filter(self.xy[part], n, SG_POLY, deriv=2, delta=1/fps, axis=0, mode="interp")
                if n == window:
                    half = n // 2
                    self.full_fit[part[half:-half]] = True
        self.raw = model_state(source, self.xy, velocity, acceleration, is_ngsim)
        self.smooth = model_state(source, smooth_xy, smooth_v, smooth_a, is_ngsim)
        # The road-axis center follows the measured front center with a half-length
        # offset along x. It stays defined independently of inferred vehicle yaw.
        self.axis_raw = self.xy.copy()
        self.axis_smooth = smooth_xy
        if is_ngsim:
            self.axis_raw[:, 0] -= 0.5 * source[:, 2]
            self.axis_smooth[:, 0] -= 0.5 * source[:, 2]

    def has_frame(self, frame):
        k = np.searchsorted(self.frames, frame)
        return k < len(self.frames) and self.frames[k] == frame

    def sample(self, frame):
        # HighD is resampled at 0.10 s only between consecutive native frames.
        q = frame + TIME * self.fps
        rounded = np.rint(q)
        q = np.where(np.abs(q - rounded) < 1e-8, rounded, q)
        left_frame = np.floor(q).astype(int)
        right_frame = np.ceil(q).astype(int)
        lo = np.searchsorted(self.frames, left_frame)
        hi = np.searchsorted(self.frames, right_frame)
        lo = np.minimum(lo, len(self.frames) - 1)
        hi = np.minimum(hi, len(self.frames) - 1)
        available = (self.frames[lo] == left_frame) & (self.frames[hi] == right_frame)
        w = q - left_frame

        def sample_array(a, is_state=False):
            x, y = a[lo], a[hi]
            out = x + w[:, None] * (y - x)
            # On an exact frame preserve even independently missing channels.
            out[lo == hi] = x[lo == hi]
            if is_state:
                dyaw = np.arctan2(np.sin(y[:, 4] - x[:, 4]), np.cos(y[:, 4] - x[:, 4]))
                out[:, 4] = x[:, 4] + w * dyaw
                out[:, 9] = x[:, 9]
            out[~available] = np.nan
            return out

        return (
            sample_array(self.raw, True), sample_array(self.smooth, True),
            sample_array(self.axis_raw), sample_array(self.axis_smooth),
            available & self.full_fit[lo] & self.full_fit[hi],
        )


class Recording:
    def __init__(self, dataset, path, window):
        self.dataset = dataset
        self.is_ngsim = dataset == "ngsim"
        self.window = window
        df, self.fps, self.audit = source_tracks(dataset, path)
        self.table = df.set_index(["id", "tick"]).sort_index()
        self.native_ids = set(df.id.unique())
        by_frame = df[["tick", "id", "x", "y", "length", "vx", "lane"]].sort_values("tick")
        self.ticks = by_frame.tick.to_numpy()
        self.by_frame = by_frame[["id", "x", "y", "length", "vx", "lane"]].to_numpy()
        # Keep only tracks requested by currently selected windows.
        self.tracks = {}

    def track(self, identifier):
        if identifier not in self.native_ids:
            return None
        if identifier not in self.tracks:
            self.tracks[identifier] = Track(self.table.loc[identifier], self.fps, self.is_ngsim, self.window)
        return self.tracks[identifier]

    def snapshot(self, tick):
        i, j = np.searchsorted(self.ticks, [tick, tick + 1])
        return self.by_frame[i:j]


def find_transition(track, source, target, reference):
    if track is None or not np.isfinite([source, target, reference]).all() or source == target:
        return np.nan, np.nan
    frames = track.frames
    lane = track.raw[:, 9]
    y = track.axis_smooth[:, 1]
    vy = track.smooth[:, 3]
    fps = track.fps
    eligible = np.flatnonzero((lane[:-1] == source) & (lane[1:] == target) & (np.diff(frames) == 1)) + 1
    if not len(eligible):
        return np.nan, np.nan
    switch = eligible[np.argmin(np.abs(frames[eligible] / fps - reference))]
    ts = frames[switch] / fps
    hold = int(np.ceil(0.60 * fps - 1e-8))
    if abs(ts - reference) > 1.1 or switch < hold or switch + hold >= len(frames):
        return np.nan, np.nan
    local = slice(switch - hold, switch + hold + 1)
    if not np.all(np.diff(frames[local]) == 1) or not np.all(lane[switch:switch + hold + 1] == target):
        return np.nan, np.nan
    shift = np.nanmedian(y[switch:switch + hold + 1]) - np.nanmedian(y[switch - hold:switch])
    toward = np.sign(shift)
    if abs(shift) < 0.15:
        return ts, np.nan
    start = np.searchsorted(frames, frames[switch] - int(round(4 * fps)))
    end = switch + 1
    eligible = (toward * vy[start:end] >= 0.35) & (lane[start:end] == source)
    starts = np.flatnonzero(eligible & ~np.r_[False, eligible[:-1]]) + start
    stops = np.flatnonzero(eligible & ~np.r_[eligible[1:], False]) + start
    for a, b in zip(starts, stops):
        if (frames[b] - frames[a]) / fps >= 0.20 - 1e-8 and (frames[switch] - frames[b]) / fps <= 0.80:
            if np.all(np.diff(frames[a:switch + 1]) == 1) and toward * (y[switch] - y[a]) >= 0.15:
                return ts, frames[a] / fps
    return ts, np.nan


def scene_pairs(record, row, tick):
    actor = int(row.subject_id)
    if row.event_type != "LaneChange":
        label = "front_vehicle" if row.event_type == "CarFollowing" else "cut_in_vehicle"
        return [(int(row.target_id), label, "event_index")] if np.isfinite(row.target_id) else []
    q = record.snapshot(tick)
    ego = q[q[:, 0] == actor][0]
    q = q[(q[:, 0] != actor) & (np.hypot(q[:, 1] - ego[1], q[:, 2] - ego[2]) <= MAX_NEIGHBOR_M)]
    direction = 1 if record.is_ngsim or ego[4] >= 0 else -1
    q = q[direction * q[:, 4] >= -0.5]
    pos = direction * (q[:, 1] - ego[1])
    if record.is_ngsim:
        pos -= direction * 0.5 * (q[:, 3] - ego[3])
    result = []
    specs = [(row.to_lane, True, "target_front"), (row.to_lane, False, "target_rear"),
             (row.from_lane, True, "original_front")]
    for lane, front, role in specs:
        choose = np.flatnonzero((q[:, 5] == lane) & (pos >= 0 if front else pos < 0))
        if len(choose):
            which = choose[np.argmin(np.abs(pos[choose]))]
            result.append((int(q[which, 0]), role, "raw_lane_id"))
    return result


def rotated_box_gap(ego, target):
    # SAT handles edge intersections. For separated rectangles the nearest
    # points can be found by checking vertices against the other rectangle.
    gap = np.full(len(ego), np.nan)
    valid = np.isfinite(ego[:, :7]).all(axis=1) & np.isfinite(target[:, :7]).all(axis=1)
    a, b = ego[valid], target[valid]
    if not len(a):
        return gap

    def axes(state):
        cc, ss = np.cos(state[:, 4]), np.sin(state[:, 4])
        return np.stack([np.column_stack([cc, ss]), np.column_stack([-ss, cc])], axis=1)

    ua, ub = axes(a), axes(b)
    ha, hb = a[:, 5:7] / 2, b[:, 5:7] / 2
    shift = b[:, :2] - a[:, :2]
    dot = np.einsum("nki,nli->nkl", ua, ub)
    pa = np.abs(np.einsum("nki,ni->nk", ua, shift))
    pb = np.abs(np.einsum("nki,ni->nk", ub, shift))
    in_a = np.all(pa <= ha + np.einsum("nkl,nl->nk", np.abs(dot), hb) + 1e-9, axis=1)
    in_b = np.all(pb <= hb + np.einsum("nkl,nk->nl", np.abs(dot), ha) + 1e-9, axis=1)
    signs = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])

    def corner_gap(sh, orientation, half_from, half_to):
        local = sh[:, None, :] + np.einsum("nki,nil->nkl", signs[None] * half_from[:, None], orientation)
        excess = np.maximum(np.abs(local) - half_to[:, None], 0)
        return np.min(np.hypot(excess[:, :, 0], excess[:, :, 1]), axis=1)

    shift_a = np.einsum("nki,ni->nk", ua, shift)
    shift_b = np.einsum("nki,ni->nk", ub, -shift)
    ba = corner_gap(shift_a, dot.transpose(0, 2, 1), hb, ha)
    ab = corner_gap(shift_b, dot, ha, hb)
    gap[valid] = np.where(in_a & in_b, 0, np.minimum(ba, ab))
    return gap


def pair_signals(ego, target, ego_axis, target_axis):
    sep = target_axis - ego_axis
    gap = np.abs(sep) - 0.5 * (ego[:, 5:7] + target[:, 5:7])
    axial = np.hypot(np.maximum(gap[:, 0], 0), np.maximum(gap[:, 1], 0))
    speed = np.sign(sep) * (ego[:, 2:4] - target[:, 2:4])
    accel = np.sign(sep[:, 0]) * (ego[:, 7] - target[:, 7])
    return np.column_stack([axial, rotated_box_gap(ego, target), gap, speed, accel])


def first_true(mask):
    indices = np.flatnonzero(mask)
    return int(indices[0]) if len(indices) else None


def first_held(mask, length=4):
    if len(mask) < length:
        return None
    return first_true(np.lib.stride_tricks.sliding_window_view(mask, length).all(axis=1))


def min_with_time(values, time):
    if not len(values) or not np.isfinite(values).all():
        return np.nan, np.nan
    k = int(np.argmin(values))
    return float(values[k]), float(time[k])


def geometry(values):
    evaluated = np.isfinite(values[CORE]).all()
    base = values[AT]
    closest, tmin = min_with_time(values[CORE], TIME[CORE])
    status = "incomplete_core"
    if evaluated:
        status = "already_near" if base <= NEAR_M else ("new_near" if closest <= NEAR_M else "control")
    result = {"core_status": status, "anchor_gap_m": base, "core_min_gap_m": closest, "core_min_gap_t_s": tmin,
              "first_near_s": np.nan, "near_min_gap_m": np.nan, "near_min_t_s": np.nan,
              "recovery_s": np.nan, "duration_or_lower_bound_s": np.nan, "episode_status": "unobserved",
              "observed_to_s": np.nan}
    missing = first_true(~np.isfinite(values[AT:]))
    end = len(TIME) if missing is None else AT + missing
    if end == AT:
        return result
    g, t = values[AT:end], TIME[AT:end]
    result.update(observed_to_s=t[-1], episode_status="no_near_observed")
    at = first_true(g <= NEAR_M)
    if at is None:
        return result
    exit_at = first_held(g[at:] > NEAR_M)
    exit_at = at + exit_at if exit_at is not None else None
    use = slice(at, exit_at if exit_at is not None else len(t))
    depth, tp = min_with_time(g[use], t[use])
    left = at == 0
    right = exit_at is None
    status_episode = ("left_censored" if left else "observed_start") + (
        "_right_censored" if right else "_recovered"
    )
    relief = t[exit_at] if not right else np.nan
    duration = (t[-1] if right else relief) - t[at]
    return dict(result, first_near_s=np.nan if left else t[at], near_min_gap_m=depth, near_min_t_s=tp,
                recovery_s=relief, duration_or_lower_bound_s=duration, episode_status=status_episode)


def brake(state, direction):
    a = direction * state[:, 7]
    before = a[PRE_BRAKE]
    late = a[LATE_BRAKE]
    if not np.isfinite(before).all() or not np.isfinite(late).all():
        hard, t_hard = "incomplete", np.nan
    elif np.any(before[-2:] <= -2.5) or first_held(before <= -2.5) is not None:
        hard, t_hard = "already_strong", np.nan
    else:
        crossing = first_held(late <= -2.5)
        hard = "new_strong" if crossing is not None else "no_new_strong"
        t_hard = TIME[LATE_BRAKE][crossing] if crossing is not None else np.nan
    drop = np.nan
    if np.isfinite(t_hard):
        j0 = int(round(t_hard * 10)) + AT
        drop = direction * (state[j0, 2] - state[j0 + 3, 2])
    scope = PAST | CORE
    j = first_held(a[scope] <= -0.50)
    weak_obs = np.isfinite(a[scope]).all()
    return {"hard_status": hard, "hard_onset_s": t_hard, "weak_window_complete": bool(weak_obs),
            "first_weak_s": TIME[scope][j] if weak_obs and j is not None else np.nan,
            "speed_drop_first_strong_0_30s_mps": drop}


def under_prefix(prefix, values):
    return {prefix + key: value for key, value in values.items()}


def choose_anchor(recording, row, legacy):
    ego = recording.track(int(row.subject_id))
    if ego is None:
        return None, "ego_not_in_raw_recording", np.nan, np.nan, np.nan, np.nan
    actor = ego
    if row.event_type == "FrontCutIn" and np.isfinite(row.target_id):
        actor = recording.track(int(row.target_id))
    switch = onset = body_entry = old = np.nan
    if row.event_type != "CarFollowing":
        switch, onset = find_transition(actor, row.from_lane, row.to_lane, row.event_reference_s)
    if row.event_type == "LaneChange" and row.event_id in legacy:
        l = legacy[row.event_id]
        old = float(l.anchor_s)
        frame = int(round(old * recording.fps))
        if ego.has_frame(frame):
            return frame, "prior_pre_move_anchor", switch, float(l.observed_lateral_onset_s), float(l.observed_first_body_entry_s), old
    if row.event_type == "LaneChange" and np.isfinite(onset):
        frame = int(np.floor((onset - BEFORE_MOVE_S) * recording.fps + 1e-7))
        if ego.has_frame(frame):
            k = np.searchsorted(ego.frames, frame)
            if ego.raw[k, 9] == row.from_lane:
                return frame, "recovered_pre_move_anchor", switch, onset, body_entry, old
    t = row.anchor_s
    if not np.isfinite(t):
        request = row.requested_anchor_s if np.isfinite(row.requested_anchor_s) else row.event_reference_s - 0.60
        t = np.floor(request * recording.fps + 1e-4) / recording.fps
        label = "requested_offset_on_native_frame"
    else:
        label = "original_offset_on_native_frame"
    if row.event_type == "LaneChange":
        label = "event_offset_for_lane_change"
    frame = int(round(t * recording.fps))
    if not ego.has_frame(frame):
        return None, "ego_missing_at_offset_frame", switch, onset, body_entry, old
    return frame, label, switch, onset, body_entry, old


def pair_row(event, ids, ego, target, rec, mat_id, column, anchor_brake, previous):
    identifier, role, role_source = ids
    er, es, ex, ez, ef = ego
    tr, ts, tx, tz, tf = target
    raw = pair_signals(er, tr, ex, tx)
    sg = pair_signals(es, ts, ez, tz)
    a = geometry(raw[:, 0])
    f = geometry(sg[:, 0])
    rp = geometry(raw[:, 1])
    fp = geometry(sg[:, 1])
    direction = 1 if rec.is_ngsim or er[AT, 2] >= 0 else -1
    row = {
        "event_id": event.event_id, "dataset": event.dataset, "recording_id": event.recording_id,
        "event_type": event.event_type, "subject_id": int(event.subject_id),
        "target_id": identifier, "target_role": role, "role_source": role_source,
        "mat_file": mat_id, "mat_column": column, "anchor_s": anchor_brake["anchor_s"],
        "anchor_ego_lane": int(er[AT, 9]), "anchor_target_lane": int(tr[AT, 9]),
        "anchor_ego_speed_mps": direction * er[AT, 2],
        "anchor_longitudinal_gap_m": raw[AT, 2], "anchor_lateral_gap_m": raw[AT, 3],
        "anchor_closing_mps": raw[AT, 4],
        "core_full_filter_support": bool(np.all((ef & tf)[CORE])),
        "past_pair_complete": bool(np.isfinite(raw[PAST, 0]).all()),
        "past_same_lane_and_long_gap_gt_1m": bool(
            np.all(er[PAST, 9] == er[AT, 9]) and np.all(tr[PAST, 9] == er[AT, 9]) and np.all(raw[PAST, 2] > 1)
        ),
        "raw_filtered_agree_new_near": a["core_status"] == f["core_status"] == "new_near",
        "raw_filtered_agree_control": a["core_status"] == f["core_status"] == "control",
        "raw_filtered_axis_status_changed": (
            a["core_status"] != f["core_status"] and "incomplete_core" not in [a["core_status"], f["core_status"]]
        ),
        "raw_rotated_axis_status_changed": (
            rp["core_status"] != a["core_status"] and "incomplete_core" not in [rp["core_status"], a["core_status"]]
        ),
    }
    row.update(under_prefix("raw_axis_", a) | under_prefix("filtered_axis_", f))
    for prefix, g in [("raw_rotated_", rp), ("filtered_rotated_", fp)]:
        keys = ["core_status", "anchor_gap_m", "core_min_gap_m", "core_min_gap_t_s",
                "first_near_s", "recovery_s", "episode_status"]
        row.update(under_prefix(prefix, {k: g[k] for k in keys}))
    for prefix, values in [("ego_raw_", anchor_brake["raw"]), ("ego_filtered_", anchor_brake["filtered"]),
                           ("target_raw_", brake(tr, direction)), ("target_filtered_", brake(ts, direction))]:
        row.update(under_prefix(prefix, values))
    old = previous.get((str(event.event_id), role, identifier))
    row["prior_same_anchor"] = False
    row["prior_new_near"] = np.nan
    row["prior_ego_strong_brake"] = np.nan
    row["prior_anchor_s"] = np.nan
    row["prior_min_vehicle_gap_m"] = np.nan
    if old is not None:
        row["prior_same_anchor"] = abs(old.anchor_s - row["anchor_s"]) <= 1e-4
        row["prior_new_near"] = old.observed_new_near_label
        row["prior_ego_strong_brake"] = old.ego_strong_brake
        row["prior_anchor_s"] = old.anchor_s
        row["prior_min_vehicle_gap_m"] = old.observed_min_clearance_m
    fit = ef & tf
    support = fit & np.isfinite(er[:, 3]) & np.isfinite(es[:, 3])
    vy_change_raw = np.diff(er[:, 3])[support[:-1] & support[1:]]
    vy_change_sg = np.diff(es[:, 3])[support[:-1] & support[1:]]
    row["ego_vy_step_raw_rms_mps"] = np.sqrt(np.mean(vy_change_raw**2)) if vy_change_raw.size else np.nan
    row["ego_vy_step_filtered_rms_mps"] = np.sqrt(np.mean(vy_change_sg**2)) if vy_change_sg.size else np.nan
    arrays = (er, tr, es, ts, ex, tx, ez, tz, raw, sg, ef, tf)
    return row, arrays


ARRAY_NAMES = ["ego_raw", "target_raw", "ego_filtered", "target_filtered", "ego_axis_center_raw",
               "target_axis_center_raw", "ego_axis_center_filtered", "target_axis_center_filtered",
               "pair_raw", "pair_filtered", "ego_filter_full_support", "target_filter_full_support"]


def save_mat(path, arrays):
    data = {"time_s": TIME[:, None],
            "state_columns": np.asarray(STATE, dtype=object)[None, :],
            "signal_columns": np.asarray(SIGNALS, dtype=object)[None, :]}
    for name, rows in zip(ARRAY_NAMES, arrays):
        dtype = np.uint8 if name.endswith("support") else np.float32
        data[name] = np.stack(rows, axis=-1).astype(dtype)
    savemat(path, data, do_compression=True)


def gather_recording(record, rows, rec_row, folder, legacy, previous, previous_near):
    events, pairs = [], []
    arrays = [[] for _ in ARRAY_NAMES]
    mat_name = "sequences/" + rec_row.dataset + "_" + rec_row.recording_id + ".mat"
    for event in rows.itertuples(index=False):
        ego_id = int(event.subject_id)
        ego_track = record.track(ego_id)
        frame, anchor_type, switch, motion, entry, old = choose_anchor(record, event, legacy)
        row = {
            "event_id": event.event_id, "dataset": event.dataset, "recording_id": event.recording_id,
            "site_group": rec_row.site_group, "event_type": event.event_type, "subject_id": ego_id,
            "event_reference_s": event.event_reference_s, "source_target_id": event.target_id,
            "from_lane": event.from_lane, "to_lane": event.to_lane, "interaction_strength": event.interaction_strength,
            "source_offset_anchor_s": event.anchor_s, "source_snapshot_status": event.snapshot_status,
            "anchor_origin": anchor_type, "anchor_native_tick": frame, "frame_rate_hz": record.fps,
            "anchor_s": frame / record.fps if frame is not None else np.nan,
            "lateral_onset_s": motion, "raw_lane_id_switch_s": switch,
            "prior_observed_body_entry_s": entry, "prior_pre_move_anchor_s": old,
            "n_pairs": 0, "n_core_pairs": 0, "n_complete_recovered_episodes": 0,
            "any_axis_filtered_near": False, "any_axis_consensus_near": False,
            "status": "unavailable",
        }
        events.append(row)
        if frame is None:
            row["status"] = anchor_type
            continue
        ego = ego_track.sample(frame)
        er, es, *_ = ego
        direction = 1 if record.is_ngsim or er[AT, 2] >= 0 else -1
        result = {"anchor_s": row["anchor_s"], "raw": brake(er, direction), "filtered": brake(es, direction)}
        row.update(under_prefix("ego_raw_", result["raw"]) | under_prefix("ego_filtered_", result["filtered"]))
        spec = scene_pairs(record, event, frame)
        for identifier, role in previous_near.get(str(event.event_id), []):
            if (identifier, role) not in [(i, r) for i, r, _ in spec]:
                spec.append((identifier, role, "previous_near_pair"))
        used = set()
        for ids in spec:
            identifier, role, _ = ids
            if identifier == ego_id or (identifier, role) in used:
                continue
            target_track = record.track(identifier)
            if target_track is None or not target_track.has_frame(frame):
                continue
            used.add((identifier, role))
            target = target_track.sample(frame)
            item, mats = pair_row(event, ids, ego, target, record, mat_name, len(pairs) + 1, result, previous)
            pairs.append(item)
            for group, signal in zip(arrays, mats):
                group.append(signal)
            row["n_pairs"] += 1
            row["n_core_pairs"] += item["filtered_axis_core_status"] != "incomplete_core"
            row["n_complete_recovered_episodes"] += item["filtered_axis_episode_status"] == "observed_start_recovered"
            row["any_axis_filtered_near"] |= item["filtered_axis_core_status"] == "new_near"
            row["any_axis_consensus_near"] |= item["raw_filtered_agree_new_near"]
        row["status"] = "usable_pairs" if row["n_pairs"] else "no_available_interaction_target"
    if pairs:
        save_mat(folder / mat_name, arrays)
    return events, pairs


def read_inputs(source, previous_run):
    events = pd.read_csv(previous_run / "selected_events.csv", dtype={"event_id": str, "recording_key": str})
    anchors = pd.read_csv(source / "anchors.csv", usecols=["event_id", "anchor_s", "requested_anchor_s",
                                                            "origin", "offset_s", "snapshot_status"],
                          dtype={"event_id": str})
    anchors = anchors[anchors.origin.eq("v2_event") & np.isclose(anchors.offset_s, -0.60)]
    events = events.merge(anchors.drop(columns=["origin", "offset_s"]), on="event_id", how="left", validate="one_to_one")
    keys = pd.read_csv(source / "recordings.csv", usecols=["recording_key", "recording_id"], dtype=str)
    events = events.merge(keys, on="recording_key", validate="many_to_one")
    recordings = pd.read_csv(previous_run / "recordings.csv", dtype={"recording_id": str})
    legacy_a = pd.read_csv(previous_run / "anchor_audit.csv", dtype={"event_id": str})
    legacy_a = legacy_a[legacy_a.anchor_origin.eq("rebuilt_pre_move") & legacy_a.status.eq("scorable")]
    legacy = {row.event_id: row for row in legacy_a.itertuples(index=False)}
    q = pd.read_csv(previous_run / "pair_results.csv", dtype={"event_id": str, "anchor_id": str, "recording_id": str})
    old_main = q[(q.event_type.ne("LaneChange") & np.isclose(q.requested_offset_s, -0.60))
                 | q.anchor_origin.eq("rebuilt_pre_move")]
    old_by_key = {(row.event_id, row.target_role, int(row.target_id)): row for row in old_main.itertuples(index=False)}
    rank = pd.read_csv(previous_run / "ranking_events.csv", dtype={"anchor_id": str, "event_id": str})
    old_pos = old_main[old_main.anchor_id.isin(rank[rank.new_near.eq(1)].anchor_id)
                       & old_main.observed_new_near_label.eq(1)]
    old_near = {event_id: [(int(row.target_id), row.target_role) for row in rows.itertuples(index=False)]
                for event_id, rows in old_pos.groupby("event_id")}
    return events, recordings, legacy, old_by_key, old_near, old_pos


def summarize(events, pairs):
    result = []
    for (dataset, scene), e in events.groupby(["dataset", "event_type"]):
        p = pairs[pairs.dataset.eq(dataset) & pairs.event_type.eq(scene)]
        usable = e[e.n_core_pairs.gt(0)]
        status = p.filtered_axis_core_status
        n = {
            "dataset": dataset, "event_type": scene, "n_indexed_events": len(e),
            "n_events_with_any_trace": int(e.n_pairs.gt(0).sum()),
            "n_events_with_complete_0_to_2_6_s_pair": len(usable),
            "n_pair_traces": len(p),
            "n_pair_complete_0_to_2_6_s": int(status.ne("incomplete_core").sum()),
            "n_pair_with_full_filter_support_in_core": int(p.core_full_filter_support.sum()),
            "n_pair_already_near_filtered": int(status.eq("already_near").sum()),
            "n_pair_new_near_axis_raw": int(p.raw_axis_core_status.eq("new_near").sum()),
            "n_pair_new_near_axis_filtered": int(status.eq("new_near").sum()),
            "n_pair_new_near_axis_both": int(p.raw_filtered_agree_new_near.sum()),
            "n_pair_new_near_rotated_raw": int(p.raw_rotated_core_status.eq("new_near").sum()),
            "n_pair_new_near_rotated_filtered": int(p.filtered_rotated_core_status.eq("new_near").sum()),
            "n_pair_new_near_all_four_geometries": int((p.raw_filtered_agree_new_near &
                 p.raw_rotated_core_status.eq("new_near") & p.filtered_rotated_core_status.eq("new_near")).sum()),
            "n_events_new_near_axis_filtered": int(usable.any_axis_filtered_near.sum()),
            "n_pairs_new_near_recovered_in_extension_axis_filtered": int((
                status.eq("new_near") & p.filtered_axis_episode_status.eq("observed_start_recovered")).sum()),
            "n_pairs_with_filtered_axis_onset_by_6_s": int(p.filtered_axis_first_near_s.notna().sum()),
            "n_pairs_with_filtered_axis_onset_and_recovery_by_6_s": int(
                p.filtered_axis_episode_status.eq("observed_start_recovered").sum()),
            "n_pairs_control_axis_both": int(p.raw_filtered_agree_control.sum()),
            "n_axis_label_changes_with_filter": int(p.raw_filtered_axis_status_changed.sum()),
            "n_usable_events_ego_raw_new_strong": int(usable.ego_raw_hard_status.eq("new_strong").sum()),
            "n_usable_events_ego_filtered_new_strong": int(usable.ego_filtered_hard_status.eq("new_strong").sum()),
            "n_usable_events_ego_both_new_strong": int((
                usable.ego_raw_hard_status.eq("new_strong") & usable.ego_filtered_hard_status.eq("new_strong")).sum()),
        }
        result.append(n)
    return pd.DataFrame(result)


def follow_controls(pairs):
    c = pairs[pairs.dataset.eq("ngsim") & pairs.event_type.eq("CarFollowing")].copy()
    c = c[c.past_same_lane_and_long_gap_gt_1m & c.raw_filtered_agree_control & c.ego_raw_weak_window_complete]
    pos = c[c.ego_raw_hard_status.eq("new_strong") & c.ego_raw_first_weak_s.ge(0.30)].copy()
    pos["response_tick"] = np.rint((pos.anchor_s + pos.ego_raw_first_weak_s) * 10).astype(np.int64)
    pos = pos.sort_values("anchor_s").drop_duplicates(["recording_id", "subject_id", "response_tick"])
    neg = c[c.ego_raw_hard_status.eq("no_new_strong") & c.ego_raw_first_weak_s.isna()]
    result = []
    variables = ["anchor_longitudinal_gap_m", "anchor_closing_mps", "anchor_ego_speed_mps"]
    tolerance = np.array([1.0, 0.5, 2.0])
    for rec, p in pos.groupby("recording_id"):
        q = neg[neg.recording_id.eq(rec)].reset_index(drop=True)
        p = p.reset_index(drop=True)
        if not len(q):
            continue
        control_ids = q.subject_id.unique()
        control_index = {key: i for i, key in enumerate(control_ids)}
        lookup = {}
        edges = []
        for lane, pp in p.groupby("anchor_ego_lane"):
            qq = q[q.anchor_ego_lane.eq(lane)]
            if qq.empty:
                continue
            scale = qq[variables].to_numpy() / tolerance
            tree = cKDTree(scale)
            for i, point, samples in zip(pp.index, pp[variables].to_numpy() / tolerance,
                                         tree.query_ball_point(pp[variables].to_numpy() / tolerance, 1 + 1e-9, p=np.inf)):
                if not len(samples):
                    continue
                for j in np.array(samples)[np.argsort(np.linalg.norm(scale[samples] - point, axis=1))]:
                    n = qq.iloc[j]
                    k = control_index[n.subject_id]
                    if n.subject_id != p.at[i, "subject_id"] and (i, k) not in lookup:
                        lookup[i, k] = qq.index[j]
                        edges.append((i, k))
        if not edges:
            continue
        i, j = np.asarray(edges).T
        graph = csr_matrix((np.ones(len(edges)), (i, j)), shape=(len(p), len(control_ids)))
        match = maximum_bipartite_matching(graph, perm_type="column")
        for i, j in enumerate(match):
            if j < 0:
                continue
            positive, control = p.iloc[i], q.iloc[lookup[i, j]]
            result.append({
                "recording_id": rec, "lane_id": int(positive.anchor_ego_lane),
                "response_event_id": positive.event_id, "control_event_id": control.event_id,
                "response_ego_id": int(positive.subject_id), "control_ego_id": int(control.subject_id),
                "response_pair_column": int(positive.mat_column), "control_pair_column": int(control.mat_column),
                "mat_file": positive.mat_file, "response_first_weak_after_anchor_s": positive.ego_raw_first_weak_s,
                "signed_gap_difference_m": positive[variables[0]] - control[variables[0]],
                "signed_closing_difference_mps": positive[variables[1]] - control[variables[1]],
                "signed_speed_difference_mps": positive[variables[2]] - control[variables[2]],
            })
    fields = ["recording_id", "lane_id", "response_event_id", "control_event_id", "response_ego_id",
              "control_ego_id", "response_pair_column", "control_pair_column", "mat_file",
              "response_first_weak_after_anchor_s", "signed_gap_difference_m",
              "signed_closing_difference_mps", "signed_speed_difference_mps"]
    matches = pd.DataFrame(result, columns=fields)
    counts = pd.DataFrame({
        "recording_id": sorted(c.recording_id.unique()),
    })
    for rowset, name in [(pos, "n_distinct_pre_response_cases"), (neg, "n_control_anchors"),
                         (matches, "n_nonreused_controls_matched")]:
        counts[name] = counts.recording_id.map(rowset.groupby("recording_id").size()).fillna(0).astype(int)
    return matches, counts


def render_filter_check(destination, pairs):
    from scipy.io import loadmat
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    use = pairs[pairs.dataset.eq("ngsim") & pairs.prior_same_anchor & pairs.prior_new_near.eq(1)]
    candidates = use[
        use.filtered_axis_core_status.ne("incomplete_core") & use.raw_rotated_core_status.eq("new_near")
        & use.core_full_filter_support
    ]
    if candidates.empty:
        return
    preferred = candidates[candidates.event_id.eq("cabfb56587021929")]
    z = preferred.iloc[0] if len(preferred) else candidates.iloc[0]
    seq = loadmat(destination / z.mat_file)
    k = int(z.mat_column) - 1
    f = np.asarray(seq["time_s"]).ravel()
    raw = seq["ego_raw"][:, :, k]
    smooth = seq["ego_filtered"][:, :, k]
    rawgap = seq["pair_raw"][:, :, k]
    smoothgap = seq["pair_filtered"][:, :, k]
    pf = np.asarray(seq["ego_filter_full_support"])[:, k].astype(bool)
    plt.rcParams.update({"font.family": ["Microsoft YaHei", "DejaVu Sans"], "axes.unicode_minus": False})
    fig, ax = plt.subplots(2, 2, figsize=(12, 6.4), sharex=True)
    traces = [
        (raw[:, 2], smooth[:, 2], "本车纵向速度 (m/s)"),
        (raw[:, 7], smooth[:, 7], "本车纵向加速度 (m/s²)"),
        (rawgap[:, 0], smoothgap[:, 0], "道路轴对齐车身净距 (m)"),
        (rawgap[:, 1], smoothgap[:, 1], "旋转车身净距 (m)"),
    ]
    for a, (y, ys, label) in zip(ax.ravel(), traces):
        a.plot(f, y, color="#647989", linewidth=1.3, label="原始轨迹口径")
        a.plot(f, ys, color="#067D77", linewidth=1.8, label="SG 平滑后")
        a.axvline(0, color="#A4A7AA", linestyle="--", linewidth=1)
        a.axvspan(0, 2.60, color="#E8F4F2", zorder=0)
        a.set_ylabel(label)
        a.grid(axis="y", alpha=.27)
        a.spines[["top", "right"]].set_visible(False)
        a.set_xlim(-1, min(4, max(f[pf])) if pf.any() else 4)
    for a in ax[1]:
        a.axhline(NEAR_M, color="#A75244", linestyle=":", linewidth=1.3, label="1 m 阈值")
        a.set_xlabel("距锚点时间 (s)")
    ax[0, 0].legend(loc="best", fontsize=9)
    fig.suptitle(f"NGSIM 原始轨迹与平滑轨迹核对  |  本车 {z.subject_id} · 对象车 {z.target_id}", fontsize=16)
    fig.tight_layout(rect=[0.01, 0.02, 0.99, 0.93])
    fig.savefig(destination / "ngsim_filter_check.png", dpi=170)
    plt.close(fig)
    pd.DataFrame([{"event_id": z.event_id, "recording_id": z.recording_id, "target_id": z.target_id,
                   "mat_file": z.mat_file, "mat_column": z.mat_column}]).to_csv(
        destination / "ngsim_filter_check_case.csv", index=False, encoding="utf-8-sig")


def write_csv(table, destination, name):
    table.to_csv(destination / name, index=False, encoding="utf-8-sig")


def run(source, previous, destination, window=9, rec_filter=()):
    events, recordings, legacy, old_pairs, prior_near, old_pos = read_inputs(source, previous)
    if rec_filter:
        events = events[events.recording_id.isin(rec_filter)]
    if events.empty:
        raise ValueError("The selected recording list contains no indexed events.")
    destination.mkdir(parents=True, exist_ok=False)
    (destination / "sequences").mkdir()
    all_events, all_pairs, inputs = [], [], []
    jobs = list(events.groupby(["dataset", "recording_id"], sort=True))
    for j, ((dataset, rec_id), rows) in enumerate(jobs, 1):
        r = recordings[recordings.dataset.eq(dataset) & recordings.recording_id.eq(rec_id)].iloc[0]
        rec = Recording(dataset, Path(r.recording_path), window)
        inputs.append({"dataset": dataset, "recording_id": rec_id, "recording_path": r.recording_path, **rec.audit})
        a, p = gather_recording(rec, rows, r, destination, legacy, old_pairs, prior_near)
        all_events.extend(a)
        all_pairs.extend(p)
        print(f"[{j}/{len(jobs)}] {dataset} {rec_id}: {len(a)} indexed events, {len(p)} pair traces", flush=True)
        del rec
    E, P = pd.DataFrame(all_events), pd.DataFrame(all_pairs)
    if P.empty:
        write_csv(E, destination, "events.csv")
        raise RuntimeError("No complete anchor states for any source car pair.")
    write_csv(E, destination, "events.csv")
    write_csv(P, destination, "vehicle_pairs.csv")
    write_csv(pd.DataFrame(inputs), destination, "raw_recording_audit.csv")
    summary = summarize(E, P)
    write_csv(summary, destination, "sample_counts.csv")
    selected = (P.raw_axis_first_near_s.notna() | P.filtered_axis_first_near_s.notna()
                | P.raw_rotated_first_near_s.notna() | P.filtered_rotated_first_near_s.notna()
                | P.prior_new_near.eq(1))
    write_csv(P[selected].copy(), destination, "near_pair_candidates.csv")
    response = E[E.n_core_pairs.gt(0) &
                 (E.ego_raw_hard_status.eq("new_strong") | E.ego_filtered_hard_status.eq("new_strong"))]
    write_csv(response, destination, "response_event_candidates.csv")
    flags = [method for method in ["raw_axis_core_status", "filtered_axis_core_status"]
             if method in P]
    flips = P.groupby(["dataset", "event_type", *flags], dropna=False).size().rename("n_pairs").reset_index()
    write_csv(flips, destination, "raw_vs_filtered_geometry_counts.csv")
    prior = old_pos[old_pos.event_id.isin(E.event_id)].copy()
    keys = ["event_id", "target_id", "target_role"]
    map_cols = keys + ["mat_file", "mat_column", "prior_same_anchor", "raw_axis_core_status",
                       "raw_rotated_core_status", "filtered_axis_core_status", "filtered_rotated_core_status",
                       "filtered_axis_first_near_s", "filtered_axis_recovery_s", "filtered_axis_episode_status"]
    audit = prior[keys + ["dataset", "recording_id", "event_type", "anchor_s", "observed_min_clearance_m",
                          "observed_first_near_s"]].merge(P[map_cols], on=keys, how="left", validate="one_to_one")
    write_csv(audit, destination, "previous_near_pairs_crosswalk.csv")
    m, mp = follow_controls(P)
    write_csv(m, destination, "ngsim_follow_matched_controls.csv")
    write_csv(mp, destination, "ngsim_follow_matched_counts.csv")
    opportunity = previous.parent / "opportunity_labels_20261130" / "lc_decision_validation_samples.csv"
    if opportunity.is_file():
        T = pd.read_csv(opportunity, dtype={"recording_id": str})
        if rec_filter:
            T = T[T.recording_id.isin(rec_filter)]
        write_csv(T, destination, "highd_lane_opportunity_labels.csv")
    render_filter_check(destination, P)
    settings = {
        "input_supplement": str(source), "prior_validation": str(previous),
        "n_events": len(E), "n_pairs": len(P), "n_source_recordings": len(jobs),
        "n_response_control_matches": len(m), "recording_filter": list(rec_filter),
        "map_filter": "Centered Savitzky-Golay applied to each continuous NGSIM vehicle segment.",
        "ngsim_window_samples": window, "ngsim_window_span_s": (window - 1) / 10, "order": SG_POLY,
        "speed_acceleration_method": "Derivative of the same NGSIM positional polynomial.",
        "warning_scope": "Centered channels are offline only. Raw past channels are available for causal scoring.",
        "time_span_s": [float(TIME[0]), float(TIME[-1])], "time_step_s": 0.1, "complete_core_s": [0, 2.6],
        "primary_geometry_label": "axis-oriented measured rectangular body clearance, raw and filtered separately",
        "near_m": NEAR_M, "recovery_observed_above_threshold_s": 0.30,
        "matching_tolerances": {"gap_m": 1.0, "relative_speed_mps": 0.5, "ego_speed_mps": 2.0},
        "same_direction_lc_radius_m": MAX_NEIGHBOR_M,
    }
    (destination / "run_manifest.json").write_text(json.dumps(settings, ensure_ascii=False, indent=2), encoding="utf-8")
    print(summary.to_string(index=False), flush=True)
    print(f"Saved {len(E)} event records, {len(P)} pair traces and {len(m)} matched controls at {destination}",
          flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--supplement", required=True, type=Path)
    parser.add_argument("--previous", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--window", type=int, default=9, choices=[5, 7, 9, 11, 13])
    parser.add_argument("--recording", action="append", default=[])
    args = parser.parse_args()
    run(args.supplement, args.previous, args.output, args.window, args.recording)

