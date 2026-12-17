"""Read HighD and NGSIM and reconstruct position, velocity and acceleration."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd
from numba import njit
from scipy.optimize import minimize_scalar


HZ = 10
FT_TO_M = .3048
TRANSITION = np.array([[1., 1., .5], [0., 1., 1.], [0., 0., 1.]])
JERK_COVARIANCE = np.array([[1/20, 1/8, 1/6], [1/8, 1/3, 1/2], [1/6, 1/2, 1.]])
INITIAL_COVARIANCE = np.diag(np.array([1., 4., 4.]))


@dataclass(frozen=True)
class Recording:
    dataset: str
    name: str
    site: str
    source: str
    path: Path


def site_for_ngsim(path):
    tag = path.stem.lower()
    if tag in {"trajectories-0400-0415", "trajectories-0500-0515", "trajectories-0515-0530"}:
        return "I-80"
    if tag in {"trajectories-0750am-0805am", "trajectories-0805am-0820am", "trajectories-0820am-0835am"}:
        return "US-101"
    return "I-80" if "i-80" in str(path).lower() else "US-101" if "us-101" in str(path).lower() else "unassigned"


def discover_recordings(highd, ngsim, standardized, mode):
    recordings = {}
    if mode != "native" and standardized:
        for dataset in ("highd", "ngsim"):
            folder = standardized / dataset
            pattern = "[0-9][0-9].csv" if dataset == "highd" else "trajectories-*.csv"
            for path in sorted(folder.glob(pattern)):
                site = "highd" if dataset == "highd" else site_for_ngsim(path)
                recordings[dataset, path.stem] = Recording(dataset, path.stem, site, "standardized", path)
    if mode != "standardized" and highd:
        for path in sorted(highd.rglob("[0-9][0-9]_tracks.csv")):
            name = path.name[:2]
            if not path.with_name(name+"_recordingMeta.csv").is_file() or not path.with_name(name+"_tracksMeta.csv").is_file():
                continue
            key = "highd", name
            if key in recordings and recordings[key].source == "native":
                raise ValueError(f"Duplicate HighD native recording {name} in {highd}")
            meta = pd.read_csv(path.with_name(name+"_recordingMeta.csv"), nrows=1)
            site = "highd_site_"+str(meta.locationId.iloc[0])
            recordings[key] = Recording("highd", name, site, "native", path)
    if mode != "standardized" and ngsim:
        # An official text recording takes precedence over a CSV copy.
        text_recordings = set()
        for extension in ("txt", "csv"):
            seen = set()
            for path in sorted(ngsim.rglob(f"trajectories-*.{extension}")):
                site = site_for_ngsim(path)
                if site == "unassigned":
                    continue
                key = "ngsim", path.stem
                if extension=="csv" and key in text_recordings:
                    continue
                if key in seen:
                    raise ValueError(f"Duplicate NGSIM .{extension} recording {path.stem} in {ngsim}")
                seen.add(key)
                recordings[key] = Recording("ngsim", path.stem, site, "native", path)
            if extension=="txt":
                text_recordings = seen
    return list(recordings[k] for k in sorted(recordings))


def highd_native(recording):
    path, key = recording.path, recording.name
    meta = pd.read_csv(path.with_name(key+"_recordingMeta.csv")).iloc[0]
    vehicles = pd.read_csv(path.with_name(key+"_tracksMeta.csv"), usecols=["id", "drivingDirection"])
    direction = vehicles.set_index("id").drivingDirection.map({1: -1, 2: 1})
    a = pd.read_csv(path, usecols=[
        "frame", "id", "x", "y", "width", "height", "laneId", "precedingId", "followingId",
    ])
    result = pd.DataFrame({
        "id": a.id, "native_tick": a.frame-1, "x_obs": a.x+a.width/2, "y_obs": a.y+a.height/2,
        "length": a.width, "width": a.height, "lane": a.laneId, "lead": a.precedingId,
        "rear": a.followingId, "direction": a.id.map(direction),
    })
    lane_rows = []
    upper = sorted(map(float, str(meta.upperLaneMarkings).split(";")))
    lower = sorted(map(float, str(meta.lowerLaneMarkings).split(";")))
    for edges, first, direction in ((upper, 2, -1), (lower, len(upper)+2, 1)):
        for lane, (a, b) in enumerate(zip(edges[:-1], edges[1:]), first):
            lane_rows.append((direction, lane, (a+b)/2, "highd_official_markings"))
    return result, float(meta.frameRate), lane_rows, None


def ngsim_native(recording):
    path = recording.path
    names = ["Vehicle_ID", "Global_Time", "Local_X", "Local_Y", "v_Length", "v_Width", "Lane_ID", "Preceding", "Following"]
    if path.suffix.lower() == ".txt":
        columns = [0, 3, 4, 5, 8, 9, 13, 14, 15]
        a = pd.read_csv(path, sep=r"\s+", header=None, usecols=columns)
        a.columns = names
    else:
        header = pd.read_csv(path,nrows=0).columns
        # The official US-101 CSVs spell the preceding-vehicle field "Preceeding".
        lead = "Preceeding" if "Preceding" not in header and "Preceeding" in header else "Preceding"
        a = pd.read_csv(path,usecols=[lead if k=="Preceding" else k for k in names])
        a = a.rename(columns={lead:"Preceding"})
    origin = int(a.Global_Time.dropna().min())
    t = a.Global_Time-origin
    if ((t.dropna() % 100) != 0).any():
        raise ValueError(f"NGSIM timestamps are not aligned at 100 ms: {path}")
    result = pd.DataFrame({
        "id": a.Vehicle_ID, "native_tick": t//100,
        # Local_Y increases along the freeway and denotes the vehicle front centre.
        "x_obs": FT_TO_M*(a.Local_Y-a.v_Length/2), "y_obs": -FT_TO_M*a.Local_X,
        "length": FT_TO_M*a.v_Length, "width": FT_TO_M*a.v_Width,
        "lane": a.Lane_ID, "lead": a.Preceding, "rear": a.Following, "direction": 1,
    })
    return result, 10., [], origin


def standard_input(recording):
    # Compatibility with ndd_pipeline/processed/standardized_tracks from the previous exporter.
    columns = ["agent_id", "frame_id", "timestamp", "x", "y", "length", "width", "lane_id", "leader_id", "follower_id"]
    a = pd.read_csv(recording.path, usecols=columns)
    for name in columns:
        a[name] = pd.to_numeric(a[name], errors="coerce")
    highd = recording.dataset == "highd"
    if highd:
        native = a.frame_id-1
        x, y = a.x+a.length/2, a.y+a.width/2
        sorted_rows = a.sort_values(["agent_id", "frame_id"])
        displacement = sorted_rows.groupby("agent_id").x.last() - sorted_rows.groupby("agent_id").x.first()
        direction = a.agent_id.map(np.sign(displacement))
        # For an unobserved heading at standstill use the recorded lane's traffic direction.
        normal = direction.ne(0) & direction.notna()
        lane_direction = direction[normal].groupby(a.lane_id[normal]).median().map(np.sign)
        direction = direction.where(normal, a.lane_id.map(lane_direction))
        fps = 25.
    else:
        rounded = np.rint(10*a.timestamp)
        if (np.abs(10*a.timestamp-rounded).dropna() > .02).any():
            raise ValueError(f"Standardized NGSIM timestamps are not on a 10 Hz grid: {recording.path}")
        native = rounded
        # The previous standardized table stores x=Local_X, y=Local_Y in metres.
        x, y, direction, fps = a.y-a.length/2, -a.x, 1, 10.
    result = pd.DataFrame({
        "id": a.agent_id, "native_tick": native, "x_obs": x, "y_obs": y,
        "length": a.length, "width": a.width, "lane": a.lane_id,
        "lead": a.leader_id, "rear": a.follower_id, "direction": direction,
    })
    return result, fps, [], None


def segment_bounds(ids, ticks, native_segments=None):
    broken = (ids[1:] != ids[:-1]) | (np.diff(ticks) != 1)
    if native_segments is not None:
        broken |= native_segments[1:]!=native_segments[:-1]
    cuts = np.flatnonzero(broken)+1
    return np.r_[0, cuts, len(ticks)].astype(np.int64)


@njit(cache=True)
def filter_matrices(ratio, largest):
    process = ratio * JERK_COVARIANCE
    gain = np.zeros((largest, 3))
    innovation = np.ones(largest)
    posterior = np.empty((largest, 3, 3))
    prior = np.empty_like(posterior)
    posterior[0] = INITIAL_COVARIANCE
    prior[0] = INITIAL_COVARIANCE
    for k in range(1, largest):
        matrix = TRANSITION @ posterior[k-1] @ TRANSITION.T + process
        scale = matrix[0, 0] + 1.
        col = matrix[:, 0].copy()
        updated = matrix - np.outer(col, col)/scale
        posterior[k] = (updated + updated.T)/2
        prior[k] = matrix
        gain[k] = col/scale
        innovation[k] = scale
    return gain, innovation, posterior, prior


@njit(cache=True)
def innovation_sums(z, bounds, gain, innovation, burn):
    square = log_scale = 0.
    count = 0
    for i in range(len(bounds)-1):
        a, b = bounds[i], bounds[i+1]
        p, v, acc = z[a], 0., 0.
        for j in range(1, b-a):
            p = p + v + .5*acc
            v = v + acc
            d = z[a+j]-p
            p += gain[j, 0]*d
            v += gain[j, 1]*d
            acc += gain[j, 2]*d
            if j >= burn:
                square += d*d/innovation[j]
                log_scale += np.log(innovation[j])
                count += 1
    return square, log_scale, count


def fit_noise(z, bounds, fps, motion_scale):
    sizes = np.diff(bounds)
    burn = max(8, int(np.ceil(fps*max(.4, 2*motion_scale))))
    valid = np.flatnonzero(sizes > 2*burn)
    if not len(valid):
        raise ValueError("No continuous tracks long enough for position-noise calibration.")
    stride = max(1, int(np.ceil(sizes[valid].sum()/60_000)))
    sample = [z[bounds[i]:bounds[i+1]] for i in valid[::stride]]
    offsets = np.r_[0, np.cumsum([len(x) for x in sample])]
    positions = np.concatenate(sample)
    # Robust short-scale residual: predict the central point from four neighbours
    # with weights exact for a quadratic displacement.
    residual = np.concatenate([x[2:-2] - (4*(x[1:-3]+x[3:-1])-x[:-4]-x[4:])/6 for x in sample])
    scale = np.median(np.abs(residual-np.median(residual)))/(.67448975*np.sqrt(1+2*(4/9+1/36)))
    variance_floor = max(float(scale)**2, 1e-8)
    bound = min(9., -6*np.log(fps*motion_scale)) if motion_scale else 9.
    if bound <= -22:
        raise ValueError("Minimum motion scale exceeds the admissible filter range.")

    def evaluate(log_ratio):
        gain, innovation, _, _ = filter_matrices(np.exp(log_ratio), int(np.diff(offsets).max()))
        sq, log_scale, count = innovation_sums(positions, offsets, gain, innovation, burn)
        variance = max(sq/count, variance_floor)
        return np.log(variance) + (sq/variance+log_scale)/count, variance, count

    fit = minimize_scalar(lambda r: evaluate(r)[0], bounds=(-22., bound), method="bounded",
                          options={"xatol": .04})
    if not fit.success:
        raise RuntimeError("Could not fit trajectory filter.")
    loss, variance, count = evaluate(fit.x)
    return np.exp(fit.x), variance, burn, {
        "position_noise_floor_m": float(np.sqrt(variance_floor)),
        "observation_sd_m": float(np.sqrt(variance)),
        "process_observation_ratio": float(np.exp(fit.x)), "fit_count": int(count),
        "fit_loss": float(loss), "near_process_cap": bool(bound-fit.x < .1),
    }


@njit(cache=True)
def filter_tracks(z, bounds, gain, innovation, variance, burn, backwards):
    causal = np.empty((len(z), 3))
    flagged = np.zeros(len(z), dtype=np.bool_)
    for i in range(len(bounds)-1):
        lo, hi = bounds[i], bounds[i+1]
        x, v, a = z[lo], 0., 0.
        causal[lo] = x, v, a
        consecutive = 0
        for j in range(1, hi-lo):
            x += v+.5*a
            v += a
            d = z[lo+j]-x
            limit = 8*np.sqrt(innovation[j]*variance)
            if j >= burn and abs(d)>limit:
                flagged[lo+j] = True
                consecutive += 1
                if consecutive < 3:
                    d = np.sign(d)*limit
            else:
                consecutive = 0
            x += gain[j, 0]*d
            v += gain[j, 1]*d
            a += gain[j, 2]*d
            causal[lo+j] = x, v, a
    smooth = causal.copy()
    for i in range(len(bounds)-1):
        lo, hi = bounds[i], bounds[i+1]
        for j in range(hi-lo-2, -1, -1):
            x, v, a = smooth[lo+j]
            xp, vp, ap = smooth[lo+j+1]
            d0, d1, d2 = xp-(x+v+.5*a), vp-(v+a), ap-a
            for k in range(3):
                back = backwards[j, k]
                smooth[lo+j, k] += back[0]*d0 + back[1]*d1 + back[2]*d2
    return smooth, causal, flagged


def fit_axis(z, bounds, fps, motion_scale):
    ratio, variance, burn, audit = fit_noise(z, bounds, fps, motion_scale)
    gain, innovation, posterior, prior = filter_matrices(ratio, int(np.diff(bounds).max()))
    cross = posterior[:-1] @ TRANSITION.T
    back = np.linalg.solve(prior[1:], np.swapaxes(cross, 1, 2))
    smooth, causal, flags = filter_tracks(z, bounds, gain, innovation, variance, burn,
                                         np.ascontiguousarray(np.swapaxes(back, 1, 2)))
    since_start = np.arange(len(z)) - np.repeat(bounds[:-1], np.diff(bounds))
    sd = np.sqrt(variance*np.maximum(np.diagonal(posterior,axis1=1,axis2=2)[since_start], 0))
    for state in (causal, smooth, sd):
        state[:, 1] *= fps
        state[:, 2] *= fps**2
    # A model-based positional scale can be smaller than the effective sensor error.
    sd[:, 0] = np.maximum(sd[:, 0], np.sqrt(variance))
    audit.update(flagged_innovations=int(flags.sum()), position_shift_rms_m=float(np.sqrt(np.mean((smooth[:,0]-z)**2))))
    return smooth, causal, sd, flags, since_start>=burn, audit


@njit(cache=True)
def output_grid(native_tick, bounds, fps):
    lo_tick = np.ceil(native_tick[bounds[:-1]]*HZ/fps-1e-8).astype(np.int32)
    hi_tick = np.floor(native_tick[bounds[1:]-1]*HZ/fps+1e-8).astype(np.int32)
    counts = np.maximum(hi_tick-lo_tick+1,0)
    tick = np.empty(counts.sum(),np.int32)
    left, right = np.empty(len(tick),np.int64), np.empty(len(tick),np.int64)
    frac = np.empty(len(tick))
    out = 0
    for i in range(len(counts)):
        base = native_tick[bounds[i]]
        for k in range(lo_tick[i], hi_tick[i]+1):
            native = k*fps/HZ-base
            a = int(np.floor(native+1e-8))
            b = int(np.ceil(native-1e-8))
            tick[out] = k
            left[out], right[out] = bounds[i]+a, bounds[i]+b
            frac[out] = native-a if b>a else 0.
            out += 1
    return tick, left, right, frac


def lane_centres(tracks, official):
    if official:
        return pd.DataFrame(official, columns=["direction","lane","y_m","source"])
    m = (tracks[tracks.lane>0].groupby(["direction","lane","id"]).y_obs
         .median().groupby(["direction","lane"]).median().rename("y_m").reset_index())
    return m.assign(source="median_of_vehicle_lane_centres")


def reconstruct(recording, ngsim_motion_scale):
    if recording.source == "standardized":
        raw, fps, lanes, origin = standard_input(recording)
    elif recording.dataset == "highd":
        raw, fps, lanes, origin = highd_native(recording)
    else:
        raw, fps, lanes, origin = ngsim_native(recording)
    n_raw = len(raw)
    identity = ["id","native_tick","direction"]
    valid = np.isfinite(raw[["x_obs","y_obs","length","width",*identity]]).all(axis=1)
    raw = raw.loc[valid & (raw.id>0) & raw.direction.abs().eq(1) & (raw.length>0) & (raw.width>0)].copy()
    integers = ["id","native_tick","lane","lead","rear","direction"]
    raw[integers] = raw[integers].fillna(0).astype(np.int32)
    raw = raw.drop_duplicates().sort_values(["id","native_tick"], ignore_index=True)
    duplicates = raw.duplicated(["id","native_tick"], keep=False)
    raw = raw.loc[~duplicates].reset_index(drop=True)
    if raw.empty:
        raise ValueError(f"No valid vehicle positions in {recording.path}")
    # Fixed body size per tracked vehicle avoids interpreting size jitter as motion.
    raw[["length","width"]] = raw.groupby("id")[["length","width"]].transform("median")
    frame = raw.native_tick.to_numpy()
    bounds = segment_bounds(raw.id.to_numpy(), frame)
    scale = ngsim_motion_scale if recording.dataset=="ngsim" else 0.
    x, fx, ux, bx, ready_x, mx = fit_axis(raw.x_obs.to_numpy(), bounds, fps, scale)
    y, fy, uy, by, ready_y, my = fit_axis(raw.y_obs.to_numpy(), bounds, fps, scale)
    tick, left, right, fraction = output_grid(frame,bounds,fps)

    def interpolate(array):
        return (array[left]+fraction*(array[right]-array[left])).astype(np.float32)

    data = {k:raw[k].to_numpy()[left] for k in ("id","direction","lane","lead","rear","length","width")}
    data["tick"] = tick
    data["native_segment"] = np.searchsorted(bounds[1:],left,side="right").astype(np.int32)
    data["native_frame_left"] = frame[left]+int(recording.dataset=="highd")
    data["native_frame_right"] = frame[right]+int(recording.dataset=="highd")
    data["x_obs"] = interpolate(raw.x_obs.to_numpy())
    data["y_obs"] = interpolate(raw.y_obs.to_numpy())
    data["outlying_position"] = bx[left] | bx[right] | by[left] | by[right]
    data["causal_ready"] = ready_x[left] & ready_y[left]
    for axis, state, past, sd in (("x",x,fx,ux),("y",y,fy,uy)):
        pos, vel, acc = axis,"v"+axis,"a"+axis
        data[pos], data[vel], data[acc] = [interpolate(state[:,i]) for i in range(3)]
        for i, k in enumerate((pos,vel,acc)):
            data[k+"_sd"] = sd[left,i].astype(np.float32)
        # This state advances from the most recent observed native frame;
        # the upper interpolation frame is used only in retrospective columns.
        dt = fraction/fps
        data[pos+"_causal"] = (past[left,0]+dt*(past[left,1]+.5*dt*past[left,2])).astype(np.float32)
        data[vel+"_causal"] = (past[left,1]+dt*past[left,2]).astype(np.float32)
        data[acc+"_causal"] = past[left,2].astype(np.float32)
    for suffix in ("","_causal"):
        vx, vy = data["vx"+suffix], data["vy"+suffix]
        justified = vx*data["direction"] > 2*data["vx_sd"]
        data["heading"+suffix] = np.where(justified,np.arctan2(vy,vx),np.pi*(data["direction"]<0)).astype(np.float32)
    tracks = pd.DataFrame(data)
    if tracks.duplicated(["id","tick"]).any():
        raise ValueError("Resampled time grid contains duplicate vehicle IDs per frame.")
    audit = {"source_rows": n_raw, "native_valid_rows":len(raw), "rows_in_conflicting_keys":int(duplicates.sum()),
             "possible_csv_row_cap":recording.dataset=="ngsim" and recording.path.suffix.lower()==".csv" and n_raw==1_048_575,
             "native_hz":fps, "clock_origin_ms":origin, "native_contiguous_segments":len(bounds)-1,
             "n_vehicle_frames":len(tracks), "ngsim_min_motion_scale_s":scale,
             **{"x_"+k:v for k,v in mx.items()}, **{"y_"+k:v for k,v in my.items()}}
    return tracks,lane_centres(tracks,lanes),audit
