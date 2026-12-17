"""Reconstruct synchronous roadside trajectories before conflict extraction."""

from pathlib import Path

import numpy as np
import pandas as pd
from numba import njit
from scipy.optimize import minimize_scalar


OUTPUT_HZ = 10
HIGH_FIELDS = [
    "frame", "id", "x", "y", "width", "height", "xVelocity", "yVelocity",
    "xAcceleration", "yAcceleration", "laneId", "precedingId", "followingId",
]
NG_INDEX = [0, 1, 3, 4, 5, 8, 9, 11, 12, 13, 14, 15]
NG_FIELDS = [
    "id", "source_frame", "clock", "local_x", "local_y", "length", "width",
    "speed", "acceleration", "lane", "preceding", "following",
]
F = np.array([[1., 1., .5], [0., 1., 1.], [0., 0., 1.]])
JERK = np.array([[1/20, 1/8, 1/6], [1/8, 1/3, 1/2], [1/6, 1/2, 1.]])
START_VARIANCE = np.diag(np.array([1., 4., 4.]))
CALIBRATION_POINTS = 55_000
CALIBRATION_BURN_IN = 8
RATIO_LOG_BOUNDS = (-22., 9.)


def recordings_in(highd_root, ngsim_root):
    found = []
    for path in sorted(Path(highd_root).glob("[0-9][0-9]_tracks.csv")):
        code = path.name[:2]
        m = pd.read_csv(path.with_name(code + "_recordingMeta.csv")).iloc[0]
        found.append(("highd", code, f"highd_site_{int(m.locationId)}", path))
    for path in sorted(Path(ngsim_root).rglob("trajectories-*.txt")):
        parts = str(path).lower()
        site = "ngsim_I80" if "i-80" in parts else "ngsim_US101" if "us-101" in parts else None
        if site:
            found.append(("ngsim", path.stem, site, path))
    keys = [(a, b) for a, b, _, _ in found]
    if not found or len(set(keys)) != len(keys):
        raise ValueError("Missing source recordings or multiple raw files for a recording.")
    return found


def native_input(dataset, path):
    if dataset == "highd":
        rec = path.name[:2]
        meta = pd.read_csv(path.with_name(rec + "_recordingMeta.csv")).iloc[0]
        vehicles = pd.read_csv(path.with_name(rec + "_tracksMeta.csv"), usecols=["id", "drivingDirection", "numFrames"])
        sign = vehicles.set_index("id").drivingDirection.map({1: -1, 2: 1})
        a = pd.read_csv(path, usecols=HIGH_FIELDS)
        count = len(a)
        a = a.dropna(subset=HIGH_FIELDS)
        df = pd.DataFrame({
            "id": a.id, "tick": a.frame - 1, "x_obs": a.x + 0.5 * a.width,
            "y_obs": a.y + 0.5 * a.height, "length": a.width, "width": a.height,
            "vx_obs": a.xVelocity, "vy_obs": a.yVelocity,
            "ax_obs": a.xAcceleration, "ay_obs": a.yAcceleration,
            "lane": a.laneId, "lead": a.precedingId, "rear": a.followingId,
            "direction": a.id.map(sign),
        })
        fps, origin = float(meta.frameRate), None
        expected = int(vehicles.numFrames.sum())
    else:
        a = pd.read_csv(path, sep=r"\s+", header=None, usecols=NG_INDEX, names=NG_FIELDS)
        count = len(a)
        a = a.dropna(subset=NG_FIELDS)
        clock = a.clock.to_numpy(np.int64)
        origin = int(clock.min())
        if np.any((clock - origin) % 100):
            raise ValueError(f"Non-uniform 10-Hz clock in {path}")
        ft = .3048
        df = pd.DataFrame({
            "id": a.id, "tick": (clock-origin)//100,
            # Local_Y is longitudinal and the reported point is the front center.
            "x_obs": ft * (a.local_y - a.length/2),
            "y_obs": -ft * a.local_x,
            "length": ft*a.length, "width": ft*a.width, "vx_obs": ft*a.speed,
            "vy_obs": np.nan, "ax_obs": ft*a.acceleration, "ay_obs": np.nan,
            "lane": a.lane, "lead": a.preceding, "rear": a.following, "direction": 1,
        })
        fps, expected = 10., None
        meta = None
    del a
    df = df[(df.length > 0) & (df.width > 0) & df.direction.notna()]
    n_invalid = count - len(df)
    df = df.drop_duplicates()
    n_duplicate = count - n_invalid - len(df)
    conflicting = df.duplicated(["id", "tick"], keep=False)
    n_conflicting_rows = int(conflicting.sum())
    df = df.loc[~conflicting].sort_values(["id", "tick"], ignore_index=True)
    for k in ("id", "tick", "lane", "lead", "rear", "direction"):
        df[k] = df[k].astype(np.int32)
    audit = {
        "n_source_rows": count, "n_invalid_or_empty_rows": n_invalid,
        "n_duplicate_rows_removed": n_duplicate, "n_conflicting_rows_excluded": n_conflicting_rows,
        "n_valid_native_rows": len(df), "n_expected_highd_native_rows": expected,
        "native_frame_rate_hz": fps, "ngsim_clock_origin_ms": origin,
    }
    return df, fps, meta, audit


def segment_bounds(ids, ticks):
    start = np.flatnonzero((ids[1:] != ids[:-1]) | (np.diff(ticks) != 1)) + 1
    return np.r_[0, start, len(ticks)].astype(np.int64)


@njit(cache=False)
def filtering_cadence(ratio, largest):
    q = ratio * JERK
    gains = np.zeros((largest, 3))
    errors = np.ones(largest)
    posterior = np.empty((largest, 3, 3))
    priors = np.empty_like(posterior)
    covariance = START_VARIANCE.copy()
    posterior[0] = covariance
    priors[0] = covariance
    for k in range(1, largest):
        pred = F @ covariance @ F.T + q
        scale = pred[0, 0] + 1.
        K = pred[:, 0] / scale
        covariance = pred - np.outer(pred[:, 0], pred[0, :]) / scale
        posterior[k] = (covariance + covariance.T)/2
        priors[k] = pred
        gains[k] = K
        errors[k] = scale
    return gains, errors, posterior, priors


@njit(cache=False)
def innovations(z, bounds, gain, error):
    square = log_scale = 0.
    count = 0
    for i in range(len(bounds)-1):
        lo, hi = bounds[i], bounds[i+1]
        x, v, a = z[lo], z[lo+1]-z[lo], 0.
        for j in range(1, hi-lo):
            xp = x + v + .5*a
            vp = v+a
            d = z[lo+j]-xp
            x, v, a = xp+gain[j, 0]*d, vp+gain[j, 1]*d, a+gain[j, 2]*d
            if j >= CALIBRATION_BURN_IN:
                square += d*d/error[j]
                log_scale += np.log(error[j])
                count += 1
    sd2 = max(square/max(count, 1), 1e-12)
    return np.log(sd2) + log_scale/max(count, 1), sd2, count


def fit_dynamics(value, bounds):
    n = np.diff(bounds)
    available = np.flatnonzero(n > 2*CALIBRATION_BURN_IN)
    if not len(available):
        raise ValueError("Recording has no continuous trajectory long enough to estimate filter noise.")
    # Select uniformly interleaved tracks for calibration. Full tracks are retained in the output.
    step = max(1, int(np.ceil(n[available].sum()/CALIBRATION_POINTS)))
    selected = available[::step]
    clips = [np.ascontiguousarray(value[bounds[i]:bounds[i+1]]) for i in selected]
    starts = np.r_[0, np.cumsum([len(z) for z in clips])]
    sizes = np.diff(starts)
    data = np.ascontiguousarray(np.concatenate(clips))

    def evaluate(log_ratio):
        g, e, _, _ = filtering_cadence(np.exp(log_ratio), int(max(sizes)))
        return innovations(data, starts, g, e)

    fit = minimize_scalar(lambda x: evaluate(x)[0], bounds=RATIO_LOG_BOUNDS, method="bounded",
                          options={"xatol": .04})
    if not fit.success:
        raise RuntimeError("Could not estimate the Kalman noise ratio.")
    score, noise, count = evaluate(fit.x)
    return float(np.exp(fit.x)), float(noise), int(count), float(score)


@njit(cache=False)
def smooth_path(z, bounds, K, back):
    xf = np.empty((len(z), 3))
    for i in range(len(bounds)-1):
        lo, hi = bounds[i], bounds[i+1]
        xp = z[lo]
        vp = z[lo+1]-xp if hi-lo > 1 else 0.
        a = 0.
        xf[lo, 0], xf[lo, 1], xf[lo, 2] = xp, vp, a
        for j in range(1, hi-lo):
            xp += vp + .5*a
            vp += a
            d = z[lo+j]-xp
            xp += K[j, 0]*d
            vp += K[j, 1]*d
            a += K[j, 2]*d
            xf[lo+j, 0], xf[lo+j, 1], xf[lo+j, 2] = xp, vp, a
        for j in range(hi-lo-2, -1, -1):
            x, v, a = xf[lo+j]
            xt, vt, at = xf[lo+j+1]
            d0, d1, d2 = xt-(x+v+.5*a), vt-(v+a), at-a
            for k in range(3):
                g = back[j, k]
                xf[lo+j, k] += g[0]*d0 + g[1]*d1 + g[2]*d2
    return xf


def fit_axis(z, bounds, hz):
    ratio, variance, count, score = fit_dynamics(z, bounds)
    largest = int(np.diff(bounds).max())
    g, _, posterior, prior = filtering_cadence(ratio, largest)
    cross = posterior[:-1] @ F.T
    back = np.linalg.solve(prior[1:], np.swapaxes(cross, 1, 2))
    back = np.ascontiguousarray(np.swapaxes(back, 1, 2))
    path = smooth_path(z, bounds, g, back)
    row_index = np.arange(len(z)) - np.repeat(bounds[:-1], np.diff(bounds))
    # Posterior filter velocity uncertainty is used to flag poorly determined headings.
    speed_std = np.sqrt(np.maximum(posterior[row_index, 1, 1], 0)*variance)*hz
    path[:, 1] *= hz
    path[:, 2] *= hz*hz
    rmse = float(np.sqrt(np.mean((path[:, 0]-z)**2)))
    meta = {"process_observation_ratio_per_sample": ratio, "observation_sd_m": np.sqrt(variance),
            "fit_innovations": count, "profile_loss": score, "position_change_rms_m": rmse}
    return path, speed_std, meta


@njit(cache=False)
def resampling_rows(native_tick, bounds, hz):
    counts = np.zeros(len(bounds)-1, np.int64)
    starts = counts.copy()
    for i in range(len(counts)):
        lo, hi = bounds[i], bounds[i+1]
        starts[i] = int(np.ceil(native_tick[lo]*OUTPUT_HZ/hz - 1e-8))
        stop = int(np.floor(native_tick[hi-1]*OUTPUT_HZ/hz + 1e-8))
        counts[i] = max(stop-starts[i]+1, 0)
    n = counts.sum()
    tick = np.empty(n, np.int32)
    left, right = np.empty(n, np.int64), np.empty(n, np.int64)
    frac = np.empty(n)
    p = 0
    for i in range(len(counts)):
        lo = bounds[i]
        native_zero = native_tick[lo]
        for j in range(counts[i]):
            k = starts[i]+j
            src = k*hz/OUTPUT_HZ - native_zero
            a = int(np.floor(src + 1e-8))
            b = int(np.ceil(src - 1e-8))
            tick[p] = k
            left[p], right[p] = lo+a, lo+b
            frac[p] = src-a if a != b else 0.
            p += 1
    return tick, left, right, frac


def reconstruct(dataset, path):
    raw, fps, header, audit = native_input(dataset, path)
    ids, frame = raw.id.to_numpy(), raw.tick.to_numpy()
    bounds = segment_bounds(ids, frame)
    x, sx, mx = fit_axis(raw.x_obs.to_numpy(), bounds, fps)
    y, sy, my = fit_axis(raw.y_obs.to_numpy(), bounds, fps)
    tick, left, right, weight = resampling_rows(frame, bounds, fps)

    def interp(v):
        a, b = v[left], v[right]
        return np.where(left == right, a, a+(b-a)*weight).astype(np.float32)

    integer = ["id", "lane", "lead", "rear", "direction"]
    result = {key: raw[key].to_numpy()[left] for key in integer}
    result["tick"] = tick
    result["native_frame_left"] = frame[left]
    result["native_frame_right"] = frame[right]
    result["native_frame_left"] += 1 if dataset == "highd" else 0
    result["native_frame_right"] += 1 if dataset == "highd" else 0
    for key in ("x_obs","y_obs","vx_obs","vy_obs","ax_obs","ay_obs","length","width"):
        result[key] = interp(raw[key].to_numpy())
    for key, arr in [("x", x[:, 0]), ("vx", x[:, 1]), ("ax", x[:, 2]),
                     ("y", y[:, 0]), ("vy", y[:, 1]), ("ay", y[:, 2]),
                     ("vx_sd", sx), ("vy_sd", sy)]:
        result[key] = interp(arr)
    moving = (result["direction"]*result["vx"] > 0) & (
        np.hypot(result["vx"],result["vy"]) > 2*np.hypot(result["vx_sd"],result["vy_sd"])
    )
    result["heading_reliable"] = moving
    result["heading"] = np.where(moving, np.arctan2(result["vy"], result["vx"]),
                                  np.pi*(result["direction"] < 0)).astype(np.float32)
    df = pd.DataFrame(result)
    if df.duplicated(["id", "tick"]).any():
        raise ValueError("Resampling produced duplicate vehicle/time keys.")
    audit["n_continuous_native_segments"] = len(bounds)-1
    audit["n_synchronized_vehicle_frames"] = len(df)
    audit["heading_reliable_fraction"] = float(moving.mean())
    audit.update({axis+"_"+key: value for axis, m in [("x", mx), ("y", my)] for key, value in m.items()})
    return df, header, audit

