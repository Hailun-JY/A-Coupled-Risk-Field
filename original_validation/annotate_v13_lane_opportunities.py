"""Label observed HighD lane-gap episodes from the existing v13 opportunity seeds."""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd


TRACK_FIELDS = [
    "id", "frame", "x", "y", "width", "height", "xVelocity", "yVelocity", "laneId",
    "precedingId", "followingId",
    "leftPrecedingId", "leftAlongsideId", "leftFollowingId",
    "rightPrecedingId", "rightAlongsideId", "rightFollowingId",
]
MIN_MOTION_SPEED_MPS = 0.35
MOTION_HOLD_S = 0.20
MOTION_LOOKBACK_S = 4.00
MOTION_TO_ENTRY_S = 0.60
MIN_MOTION_DISPLACEMENT_M = 0.15
ENTRY_CONFIRM_S = 0.60
CLOSURE_CONFIRM_S = 0.60
START_HISTORY_S = 0.20
DIRECT_MAX_S = 0.60


def input_seeds(source):
    keys = ["opportunity_id", "anchor_id"]
    seeds = pd.read_csv(source / "opportunities.csv", dtype={name: str for name in keys})
    outcomes = pd.read_csv(
        source / "opportunity_outcomes.csv",
        usecols=keys + ["behavior", "observation_status"],
        dtype={name: str for name in keys},
    )
    anchors = pd.read_csv(
        source / "anchors.csv",
        usecols=["anchor_id", "anchor_s", "event_id", "event_type", "offset_s"],
        dtype={"anchor_id": str, "event_id": str},
    )
    recordings = pd.read_csv(
        source / "recordings.csv",
        usecols=["recording_key", "dataset", "recording_id"],
        dtype={"recording_id": str},
    )
    return (
        seeds.merge(outcomes, on=keys, validate="one_to_one")
        .merge(anchors, on="anchor_id", validate="many_to_one")
        .merge(recordings, on="recording_key", validate="many_to_one")
    )


def lane_bounds(meta):
    # Same lane numbering as V13SupplementRecording.highd_lanes.
    upper = sorted(map(float, meta.upperLaneMarkings.split(";")))
    lower = sorted(map(float, meta.lowerLaneMarkings.split(";")))
    lanes = {}
    for marks, first, direction in [(upper, 2, -1), (lower, len(upper) + 2, 1)]:
        if not np.isfinite(marks).all() or not (np.diff(marks) > 0).all():
            raise ValueError("Invalid HighD lane markings")
        for index, (lo, hi) in enumerate(zip(marks, marks[1:]), first):
            lanes[index] = (lo, hi, direction)
    return lanes


def frames_for(seconds, fps):
    return int(np.ceil(seconds * fps - 1e-8))


def run_starts(mask):
    return np.flatnonzero(mask & ~np.r_[False, mask[:-1]])


def movement_onset(ego, toward, entry, fps):
    lower = max(0, entry - frames_for(MOTION_LOOKBACK_S, fps))
    speed = toward * ego.yVelocity.to_numpy()
    center = (ego.y + 0.5 * ego.height).to_numpy()
    moving = speed >= MIN_MOTION_SPEED_MPS
    if entry < 1:
        return None
    starts = run_starts(moving)
    stops = np.flatnonzero(moving & ~np.r_[moving[1:], False])
    for start, stop in zip(starts, stops):
        if start < lower or start >= entry:
            continue
        if stop - start < frames_for(MOTION_HOLD_S, fps):
            continue
        if stop < entry - frames_for(MOTION_TO_ENTRY_S, fps):
            continue
        if toward * (center[entry] - center[start]) >= MIN_MOTION_DISPLACEMENT_M:
            return int(start)
    return None


def frame_neighbors(ego, source_lane, target_lane, toward, direction):
    # At center entry, HighD switches target-lane neighbors to the current lane.
    side = "left" if toward * direction < 0 else "right"
    original = ego.laneId.to_numpy() == source_lane
    target = ego.laneId.to_numpy() == target_lane
    front = np.where(original, ego[side + "PrecedingId"], np.where(target, ego.precedingId, 0))
    rear = np.where(original, ego[side + "FollowingId"], np.where(target, ego.followingId, 0))
    alongside = np.where(original, ego[side + "AlongsideId"], 0)
    return front, rear, alongside


def locked_gap(ego, front, rear, ids, target_lane, bounds, nav):
    lo, hi, direction = bounds
    front_id, rear_id = ids
    f_id, r_id, alongside = nav
    center = ego.x.to_numpy() + 0.5 * ego.width.to_numpy()
    f_center = (front.x + 0.5 * front.width).to_numpy()
    r_center = (rear.x + 0.5 * rear.width).to_numpy()
    front_gap = direction * (f_center - center) - 0.5 * (ego.width.to_numpy() + front.width.to_numpy())
    rear_gap = direction * (center - r_center) - 0.5 * (ego.width.to_numpy() + rear.width.to_numpy())
    visible = front.x.notna().to_numpy() & rear.x.notna().to_numpy()
    f_y = (front.y + 0.5 * front.height).to_numpy()
    r_y = (rear.y + 0.5 * rear.height).to_numpy()
    in_target = (
        front.laneId.eq(target_lane).to_numpy() & rear.laneId.eq(target_lane).to_numpy()
        & (f_y >= lo - 0.12) & (f_y <= hi + 0.12)
        & (r_y >= lo - 0.12) & (r_y <= hi + 0.12)
    )
    same_gap = (
        visible & in_target & (front_gap > 0) & (rear_gap > 0)
        & (f_id == front_id) & (r_id == rear_id) & (alongside == 0)
    )
    return front_gap, rear_gap, visible, same_gap


def episode_end(ego, start, open_before_entry, overlap, same_gap, visible, settings):
    target_lane, source_lane, fps = settings
    body_or_loss = np.flatnonzero(~open_before_entry[start:])
    if len(body_or_loss) == 0:
        return len(ego) - 1, "unresolved", "ego_track_ended", None
    stop = start + int(body_or_loss[0])
    lane_ids = ego.laneId.to_numpy()
    if overlap[stop]:
        if not same_gap[stop]:
            return stop, "unresolved", "target_gap_changed_or_unobserved_at_entry", None
        # Require uninterrupted body contact and stable target-lane assignment.
        first_not_touch = np.flatnonzero(~overlap[stop:])
        last_touch = stop + int(first_not_touch[0]) if len(first_not_touch) else len(ego)
        center_hits = np.flatnonzero(lane_ids[stop:last_touch] == target_lane)
        if len(center_hits):
            center = stop + int(center_hits[0])
            check = center + frames_for(ENTRY_CONFIRM_S, fps)
            if check < last_touch and np.all(lane_ids[center:check + 1] == target_lane):
                return stop, "entered_same_gap", "sustained_target_lane_entry", check
        return stop, "unresolved", "entry_not_confirmed", None

    # Confirm that the gap has ceased to be available while its two former
    # boundary vehicles and the ego are still visible.
    check = stop + frames_for(CLOSURE_CONFIRM_S, fps)
    if check >= len(ego) or not np.all(visible[stop:check + 1]):
        return stop, "unresolved", "lost_observation_before_closure_confirmed", None
    if np.any(open_before_entry[stop:check + 1]):
        return stop, "unresolved", "gap_interruption_under_confirmation_window", None
    if np.any(overlap[stop:check + 1]):
        return stop, "unresolved", "target_entry_during_closure_confirmation", None
    other = lane_ids[stop:check + 1]
    if other[0] != source_lane and np.all(other == other[0]):
        return stop, "gap_ended_without_entry", "ego_changed_to_other_lane", check
    return stop, "gap_ended_without_entry", "gap_closed_or_replaced", check


def label_seed(row, tracks, lanes, fps, episode_rows):
    source = int(row.ego_lane)
    target = int(row.candidate_lane)
    if source not in lanes or target not in lanes or abs(source - target) != 1:
        return {"audit_status": "source_or_candidate_not_drivable_adjacent"}
    slo, shi, direction = lanes[source]
    lo, hi, target_direction = lanes[target]
    if direction != target_direction or min(abs(slo - hi), abs(shi - lo)) > 1e-6:
        return {"audit_status": "source_or_candidate_not_drivable_adjacent"}

    subject = int(row.subject_id)
    frame = int(round(row.anchor_s * fps)) + 1
    audit = {"raw_anchor_frame": frame}
    if abs(row.anchor_s - (frame - 1) / fps) > 1e-4 or subject not in tracks.index.levels[0]:
        return dict(audit, audit_status="anchor_not_matched_to_raw_frame")
    ego = tracks.loc[subject]
    if frame not in ego.index:
        return dict(audit, audit_status="anchor_not_matched_to_raw_frame")
    # Only the contiguous observations around this seed define this episode.
    all_frames = ego.index.to_numpy()
    anchor = int(ego.index.get_loc(frame))
    breaks = np.flatnonzero(np.diff(all_frames) != 1) + 1
    split = np.searchsorted(breaks, anchor, side="right")
    first = breaks[split - 1] if split else 0
    last = breaks[split] if split < len(breaks) else len(ego)
    ego = ego.iloc[first:last]
    at = anchor - first
    if ego.laneId.iat[at] != source:
        return dict(audit, audit_status="raw_source_lane_mismatch")
    overlap = (ego.y.to_numpy() + ego.height.to_numpy() > lo + 1e-8) & (ego.y.to_numpy() < hi - 1e-8)
    audit["raw_body_in_candidate_lane"] = bool(overlap[at])
    if overlap[at]:
        return dict(audit, audit_status="body_already_overlaps_candidate_at_anchor")
    toward = int(np.sign(target - source))
    nav = frame_neighbors(ego, source, target, toward, direction)
    front_id, rear_id, alongside = (int(values[at]) for values in nav)
    audit.update(raw_front_id=front_id or np.nan, raw_rear_id=rear_id or np.nan)
    if alongside:
        return dict(audit, audit_status="side_by_side_vehicle_blocks_gap_at_anchor")
    if not front_id or not rear_id:
        return dict(audit, audit_status="two_gap_boundary_vehicles_not_visible")
    supplied = (row.candidate_front_id, row.candidate_rear_id)
    if any(pd.notna(old) and int(old) != new for old, new in zip(supplied, (front_id, rear_id))):
        return dict(audit, audit_status="source_boundary_ids_disagree_with_raw")
    if not all(identifier in tracks.index.levels[0] for identifier in (front_id, rear_id)):
        return dict(audit, audit_status="two_gap_boundary_vehicles_not_visible")

    front = tracks.loc[front_id].reindex(ego.index)
    rear = tracks.loc[rear_id].reindex(ego.index)
    front_gap, rear_gap, visible, same_gap = locked_gap(
        ego, front, rear, (front_id, rear_id), target, lanes[target], nav,
    )
    source_lane = ego.laneId.to_numpy() == source
    open_before_entry = same_gap & source_lane & ~overlap
    if not open_before_entry[at]:
        return dict(audit, audit_status="raw_bumper_gap_not_open_at_anchor")
    prior_closed = np.flatnonzero(~open_before_entry[:at])
    start = int(prior_closed[-1]) + 1 if len(prior_closed) else 0
    start_frame = int(ego.index[start])
    key = f"highd_{row.recording_id}_{subject}_{source}_{target}_{front_id}_{rear_id}_{start_frame}"
    if key in episode_rows:
        return dict(audit, audit_status="episode_found", episode_id=key)

    end, outcome, end_reason, confirmation = episode_end(
        ego, start, open_before_entry, overlap, same_gap, visible, (target, source, fps),
    )
    history = frames_for(START_HISTORY_S, fps)
    pre = slice(max(0, start - history), start)
    start_seen = bool(
        start >= history
        and np.all(visible[pre] & source_lane[pre] & ~overlap[pre] & ~open_before_entry[pre])
    )
    speed_before_start = ego.yVelocity.to_numpy()[max(0, start - history):start + 1]
    straight_at_start = bool(np.all(np.abs(speed_before_start) < MIN_MOTION_SPEED_MPS))
    onset = movement_onset(ego, toward, end, fps) if outcome == "entered_same_gap" else None
    delay = (onset - start) / fps if onset is not None else np.nan
    if not start_seen:
        label_status = "opportunity_start_unobserved_or_not_separated"
    elif not straight_at_start:
        label_status = "ego_already_moving_laterally_at_gap_start"
    elif outcome == "entered_same_gap" and (onset is None or delay <= 0):
        label_status = "lateral_onset_unconfirmed_or_already_started"
    elif outcome == "gap_ended_without_entry" and (end - start) / fps < DIRECT_MAX_S:
        label_status = "gap_ended_before_minimum_observation"
    elif outcome == "unresolved":
        label_status = end_reason
    else:
        label_status = "included"

    decision = ""
    if label_status == "included":
        if outcome == "gap_ended_without_entry":
            decision = "not_adopted"
        else:
            decision = "direct_entry" if delay <= DIRECT_MAX_S + 1e-8 else "wait_then_enter"

    episode_rows[key] = {
        "episode_id": key, "dataset": row.dataset, "recording_id": row.recording_id,
        "subject_id": subject, "source_lane": source, "candidate_lane": target,
        "front_id": front_id, "rear_id": rear_id, "fps": fps,
        "first_open_frame": start_frame, "first_open_s": (start_frame - 1) / fps,
        "observed_gap_start": start_seen, "ego_straight_at_first_open": straight_at_start,
        "end_frame": int(ego.index[end]), "end_s": (int(ego.index[end]) - 1) / fps,
        "duration_observed_s": (end - start) / fps,
        "confirmed_through_frame": int(ego.index[confirmation]) if confirmation is not None else np.nan,
        "observed_lateral_onset_s": (int(ego.index[onset]) - 1) / fps if onset is not None else np.nan,
        "start_to_lateral_onset_s": delay,
        "initial_front_gap_m": front_gap[start], "initial_rear_gap_m": rear_gap[start],
        "initial_ego_speed_mps": direction * ego.xVelocity.iat[start],
        "initial_front_speed_mps": direction * front.xVelocity.iat[start],
        "initial_rear_speed_mps": direction * rear.xVelocity.iat[start],
        "observed_outcome": outcome, "end_reason": end_reason,
        "label_status": label_status, "decision_label": decision,
    }
    return dict(audit, audit_status="episode_found", episode_id=key)


def previous_counts(folder):
    geometry = pd.read_csv(folder / "geometry_metrics.csv")
    primary = geometry.query("anchor_group == 'primary' and method == 'constant_velocity'")
    entries = pd.read_csv(folder / "entry_metrics.csv").query("method == 'constant_velocity'")
    ranking = pd.read_csv(folder / "ranking_events.csv")
    execution = pd.read_csv(folder / "lc_execution_scores.csv")
    matches = pd.read_csv(folder / "lc_similar_margin_matches.csv")
    comparisons = pd.read_csv(folder / "entry_results.csv").query(
        "anchor_origin == 'rebuilt_pre_move' and motion_phase == 'before_lateral_start' and same_vehicle == 1"
    ).dropna(subset=["predicted_gap_m", "observed_gap_m"])
    methods = comparisons.groupby(["anchor_id", "side"]).method.transform("nunique")
    comparisons = comparisons[methods.eq(2)].drop_duplicates(["anchor_id", "side"])
    selected = pd.read_csv(folder / "selected_events.csv")
    audit = pd.read_csv(folder / "label_audit.csv").query("status == 'ok'")
    rows = []
    for dataset in sorted(selected.dataset.unique()):
        for kind, z in selected[selected.dataset.eq(dataset)].groupby("event_type"):
            rows.append((dataset, kind, "selected_strict", "event", len(z), np.nan))
        for z in primary[primary.dataset.eq(dataset)].itertuples():
            rows.extend([
                (dataset, z.event_type, "primary_geometry_complete", "event", z.n_events, np.nan),
                (dataset, z.event_type, "primary_geometry_complete", "vehicle_pair", z.n_complete_pairs, np.nan),
                (dataset, z.event_type, "observed_min_after_anchor", "vehicle_pair", z.n_min_after_anchor, np.nan),
            ])
        for z in entries[entries.dataset.eq(dataset)].itertuples():
            if z.side == "front":
                rows.append((dataset, "LaneChange", "pre_move_scorable", "event", z.n_pre_move, np.nan))
            rows.append((dataset, "LaneChange", "entry_gap_both_methods_" + z.side,
                         "target_side_record", z.n_comparable_common, np.nan))
        comparable = comparisons[comparisons.dataset.eq(dataset)]
        both = comparable.groupby("anchor_id").side.nunique().eq(2).sum()
        rows.extend([
            (dataset, "LaneChange", "entry_gap_either_side_comparable", "event", comparable.event_id.nunique(), np.nan),
            (dataset, "LaneChange", "entry_gap_both_sides_comparable", "event", int(both), np.nan),
        ])
        exe = execution[execution.dataset.eq(dataset)]
        rows.extend([
            (dataset, "LaneChange", "execution_post_entry_complete", "event", exe.event_id.nunique(), np.nan),
            (dataset, "LaneChange", "execution_post_entry_complete", "target_side_record", len(exe), np.nan),
            (dataset, "LaneChange", "similar_margin_matches", "two_event_comparison",
             int(matches.dataset.eq(dataset).sum()), np.nan),
            (dataset, "all", "old_label_audit_complete", "vehicle_pair_window",
             int(audit.dataset.eq(dataset).sum()), np.nan),
        ])
        for kind, z in ranking[ranking.dataset.eq(dataset)].groupby("event_type"):
            rows.append((dataset, kind, "new_near_ranking_complete", "event", len(z), int(z.new_near.sum())))
    return pd.DataFrame(rows, columns=["dataset", "scenario", "analysis", "unit", "n_usable", "n_positive"])


def write_counts(episodes, seeds, destination):
    selected = episodes[episodes.decision_label.ne("")]
    labels = selected.groupby("decision_label").agg(
        n_episodes=("episode_id", "size"), n_recordings=("recording_id", "nunique"),
        n_seed_rows=("n_seed_rows", "sum"),
    )
    labels = labels.reindex(["direct_entry", "wait_then_enter", "not_adopted"], fill_value=0)
    if len(selected):
        vehicles = selected.drop_duplicates(["decision_label", "recording_id", "subject_id"])
        labels["n_vehicle_recording_units"] = vehicles.groupby("decision_label").size().reindex(
            labels.index, fill_value=0,
        )
    labels.to_csv(destination / "decision_label_counts.csv", encoding="utf-8-sig")
    report = pd.concat([
        seeds.groupby("audit_status").size().rename("n").reset_index().rename(columns={"audit_status": "status"})
        .assign(unit="seed_row", section="anchor_audit"),
        episodes.groupby("observed_outcome").size().rename("n").reset_index()
        .rename(columns={"observed_outcome": "status"}).assign(unit="episode", section="observed_outcome"),
        episodes.groupby("label_status").size().rename("n").reset_index().rename(columns={"label_status": "status"})
        .assign(unit="episode", section="three_class_eligibility"),
    ])
    report[["section", "unit", "status", "n"]].to_csv(
        destination / "annotation_audit_counts.csv", index=False, encoding="utf-8-sig",
    )
    alternatives = []
    delays = selected.loc[selected.observed_outcome.eq("entered_same_gap"), "start_to_lateral_onset_s"]
    # Keep the same eligible episodes. Only the direct/wait boundary changes.
    for cutoff in [0.40, DIRECT_MAX_S, 0.80, 1.00]:
        alternatives.append((cutoff, int((delays <= cutoff + 1e-8).sum()),
                             int((delays > cutoff + 1e-8).sum()), int(selected.decision_label.eq("not_adopted").sum())))
    pd.DataFrame(alternatives, columns=["direct_cutoff_s", "direct_entry", "wait_then_enter", "not_adopted"]).to_csv(
        destination / "timing_cutoff_sensitivity.csv", index=False, encoding="utf-8-sig",
    )
    print(labels.to_string(), flush=True)


def draw_opportunity_examples(raw_highd, episodes, destination):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    names = {"direct_entry": "直接采用", "wait_then_enter": "等待后采用", "not_adopted": "机会未采用"}
    closed = episodes[episodes.end_reason.eq("gap_closed_or_replaced")]
    choices = []
    for label, name in names.items():
        options = episodes[episodes.decision_label.eq(label)]
        if options.empty:
            continue
        value = "start_to_lateral_onset_s"
        if label == "not_adopted":
            value = "duration_observed_s"
            if not closed.empty:
                options = closed[closed.decision_label.eq(label)]
        selection = (options[value] - options[value].median()).abs().idxmin()
        choices.append((name, options.loc[selection]))
    if not choices:
        return

    plt.rcParams.update({"font.family": ["Microsoft YaHei", "DejaVu Sans"], "axes.unicode_minus": False})
    fig, axes = plt.subplots(2, len(choices), figsize=(5.15 * len(choices), 7.0), squeeze=False)
    for (title, case), (top, bottom) in zip(choices, axes.T):
        rec = str(case.recording_id).zfill(2)
        meta = pd.read_csv(raw_highd / f"{rec}_recordingMeta.csv").iloc[0]
        fields = ["id", "frame", "x", "y", "width", "height"]
        ids = [case.subject_id, case.front_id, case.rear_id]
        tracks = pd.read_csv(raw_highd / f"{rec}_tracks.csv", usecols=fields)
        tracks = tracks[tracks.id.isin(ids)].drop_duplicates()
        unique = ~tracks.duplicated(["id", "frame"], keep=False)
        tracks = tracks[unique].set_index(["id", "frame"])
        frames = np.arange(case.first_open_frame - 5, int(case.confirmed_through_frame) + 1)
        ego, front, rear = (tracks.loc[identifier].reindex(frames) for identifier in ids)
        lo, hi, direction = lane_bounds(meta)[case.candidate_lane]
        body = ego.y + ego.height - lo if case.candidate_lane > case.source_lane else hi - ego.y
        cx = ego.x + 0.5 * ego.width
        forward_gap = direction * (front.x + 0.5 * front.width - cx) - 0.5 * (ego.width + front.width)
        rear_gap = direction * (cx - rear.x - 0.5 * rear.width) - 0.5 * (ego.width + rear.width)
        time = (frames - case.first_open_frame) / case.fps
        end = case.duration_observed_s
        for ax in (top, bottom):
            ax.axvspan(0, end, color="#E8EFF5", zorder=0)
            ax.axvline(0, color="#8192A4", linewidth=1, zorder=1)
            ax.axvline(end, color="#99544B", linewidth=1.4, zorder=1)
            ax.axhline(0, color="#76818A", linewidth=0.9, linestyle=":", zorder=1)
            if pd.notna(case.start_to_lateral_onset_s):
                ax.axvline(case.start_to_lateral_onset_s, color="#087F76", linewidth=1.4, linestyle="--")
            ax.set_xlim(time[0], time[-1])
            ax.grid(axis="y", linewidth=0.55, alpha=0.25)
            ax.spines[["top", "right"]].set_visible(False)
        top.plot(time, body, color="#233F59", linewidth=2)
        top.set_title(f"{title}  |  录制 {rec} · 本车 {int(case.subject_id)}", fontsize=13, loc="left", pad=10)
        if pd.notna(case.start_to_lateral_onset_s):
            details = f"横移 {case.start_to_lateral_onset_s:.2f} s  ·  入道 {end:.2f} s"
        else:
            details = f"机会于 {end:.2f} s 结束，确认期内未入道"
        top.text(0.025, 0.93, details, transform=top.transAxes, va="top", fontsize=10,
                 bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.9, "pad": 3})
        bottom.plot(time, forward_gap, color="#3874B1", linewidth=1.9,
                    label=f"前车 {int(case.front_id)}")
        bottom.plot(time, rear_gap, color="#C66E24", linewidth=1.9,
                    label=f"后车 {int(case.rear_id)}")
        bottom.legend(loc="best", framealpha=0.92, fontsize=9)
        bottom.set_xlabel("距该候选间隙出现的时间 (s)")
    axes[0, 0].set_ylabel("车身向候选车道的进入量 (m)")
    axes[1, 0].set_ylabel("与锁定车辆的纵向净间隙 (m)")
    fig.suptitle("HighD 候选换道间隙的三类轨迹结局", fontsize=17, x=0.51, y=0.98)
    fig.legend(handles=[
        Line2D([], [], color="#087F76", linestyle="--", label="持续横移开始"),
        Line2D([], [], color="#99544B", label="开始入道或间隙结束"),
        Line2D([], [], color="#76818A", linestyle=":", label="进入量或净间隙为零"),
    ], loc="lower center", ncol=3, frameon=False, fontsize=10)
    fig.subplots_adjust(left=0.07, right=0.985, top=0.88, bottom=0.145, hspace=0.34, wspace=0.22)
    fig.savefig(destination / "gap_episode_examples.png", dpi=170, facecolor="white")
    plt.close(fig)


def run(source, highd, validation, destination):
    seeds = input_seeds(source)
    episode_rows = {}
    decisions = []
    track_audit = []
    for (dataset, recording), rows in seeds.groupby(["dataset", "recording_id"], sort=True):
        if dataset != "highd":
            decisions.extend(
                {"opportunity_id": item, "audit_status": "dataset_without_raw_lane_annotation"}
                for item in rows.opportunity_id
            )
            continue
        path = highd / recording
        meta = pd.read_csv(path.with_name(path.name + "_recordingMeta.csv")).iloc[0]
        lanes = lane_bounds(meta)
        fps = float(meta.frameRate)
        tracks = pd.read_csv(path.with_name(path.name + "_tracks.csv"), usecols=TRACK_FIELDS)
        n_read = len(tracks)
        tracks = tracks.dropna(subset=TRACK_FIELDS)
        n_valid = len(tracks)
        tracks = tracks.drop_duplicates()
        conflict = tracks.duplicated(["id", "frame"], keep=False)
        keys_conflicting = tracks.loc[conflict, ["id", "frame"]].drop_duplicates()
        expected = pd.read_csv(path.with_name(path.name + "_tracksMeta.csv"), usecols=["numFrames"])
        track_audit.append({
            "recording_id": recording, "n_input_rows": n_read,
            "n_rows_with_missing_track_fields": n_read - n_valid,
            "n_exact_duplicate_rows_removed": n_valid - len(tracks),
            "n_conflicting_vehicle_frames": len(keys_conflicting),
            "n_expected_frames_from_track_metadata": int(expected.numFrames.sum()),
            "n_usable_vehicle_frames": int((~conflict).sum()),
            "possible_excel_row_cap": n_read == 1048575,
        })
        # Conflicting versions remain unobserved and can censor an episode.
        tracks = tracks.loc[~conflict].set_index(["id", "frame"]).sort_index()
        for row in rows.itertuples():
            decisions.append({
                "opportunity_id": row.opportunity_id,
                **label_seed(row, tracks, lanes, fps, episode_rows),
            })
    labels = pd.DataFrame(episode_rows.values())
    if labels.empty:
        labels = pd.DataFrame(columns=[
            "episode_id", "recording_id", "subject_id", "observed_outcome",
            "end_reason", "label_status", "decision_label", "start_to_lateral_onset_s",
        ])
    decisions = pd.DataFrame(decisions).reindex(columns=[
        "opportunity_id", "raw_anchor_frame", "raw_body_in_candidate_lane", "raw_front_id",
        "raw_rear_id", "audit_status", "episode_id",
    ])
    seed_audit = seeds.merge(decisions, on="opportunity_id", validate="one_to_one")
    linked = seed_audit[seed_audit.episode_id.notna()].sort_values("anchor_s")
    groups = linked.groupby("episode_id").agg(
        n_seed_rows=("opportunity_id", "size"), first_seed_opportunity_id=("opportunity_id", "first"),
        first_seed_anchor_s=("anchor_s", "first"), first_seed_origin=("origin", "first"),
    )
    labels = labels.merge(groups, on="episode_id", validate="one_to_one")
    seed_audit = seed_audit.merge(
        labels[["episode_id", "observed_outcome", "label_status", "decision_label"]],
        on="episode_id", how="left", validate="many_to_one",
    )
    destination.mkdir(parents=True, exist_ok=False)
    labels.to_csv(destination / "annotated_gap_episodes.csv", index=False, encoding="utf-8-sig")
    eligible = labels[labels.decision_label.ne("")].copy()
    eligible["behavior_zh"] = eligible.decision_label.map({
        "direct_entry": "直接采用", "wait_then_enter": "等待后采用", "not_adopted": "机会未采用",
    })
    eligible.to_csv(destination / "lc_decision_validation_samples.csv", index=False, encoding="utf-8-sig")
    seed_audit.to_csv(destination / "seed_annotation_audit.csv", index=False, encoding="utf-8-sig")
    write_counts(labels, seed_audit, destination)
    pd.DataFrame(track_audit).to_csv(destination / "raw_recording_audit.csv", index=False, encoding="utf-8-sig")
    previous_counts(validation).to_csv(
        destination / "previous_validation_usable_counts.csv", index=False, encoding="utf-8-sig",
    )
    settings = {
        "input_supplement": str(source), "raw_highd": str(highd),
        "previous_validation": str(validation), "min_longitudinal_bumper_gap_m": 0,
        "start_history_s": START_HISTORY_S, "motion_speed_mps": MIN_MOTION_SPEED_MPS,
        "motion_hold_s": MOTION_HOLD_S, "motion_lookback_s": MOTION_LOOKBACK_S,
        "motion_to_entry_s": MOTION_TO_ENTRY_S, "motion_displacement_m": MIN_MOTION_DISPLACEMENT_M,
        "direct_max_s": DIRECT_MAX_S, "stable_entry_s": ENTRY_CONFIRM_S,
        "stable_closure_s": CLOSURE_CONFIRM_S,
        "outcome_window": "available continuous raw track; loss of visibility remains unresolved",
    }
    (destination / "annotation_settings.json").write_text(json.dumps(settings, indent=2), encoding="utf-8")
    draw_opportunity_examples(highd, eligible, destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ["supplement", "highd", "validation", "output"]:
        parser.add_argument(f"--{arg}", type=Path, required=True)
    args = parser.parse_args()
    run(args.supplement, args.highd, args.validation, args.output)

