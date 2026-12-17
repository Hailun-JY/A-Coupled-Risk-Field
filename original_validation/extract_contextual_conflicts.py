"""Extract highway interactions and cross-fit context-dependent conflict scores."""

import argparse
import json
import os
from pathlib import Path

import numpy as np
import pandas as pd
from numba import njit
from scipy.special import ndtr
from sklearn.tree import DecisionTreeRegressor
from sklearn.model_selection import GroupKFold

from reconstruct_context_trajectory import OUTPUT_HZ, recordings_in, reconstruct, segment_bounds
from assemble_v13_interaction_evolution import rotated_box_gap


SCENES = ["CarFollowing", "LaneChange", "FrontCutIn"]
FEATURES = ["length_i", "length_j", "hx_j", "hy_j", "delta_v",
            "delta_v2", "speed_i2", "speed_j2", "acc_i", "rho"]
REF_INTENSITY = 17.
REF_TTC = 4.2
REF_N_FRAMES = 10
REPORT_LEVELS = [10., REF_INTENSITY, 25., 50.]
COMMIT_UNIFIED = "401f26d3a73b410342fc28f3fb1b87329cab7d94"
COMMIT_CAR100 = "a9db69192bbc2c9c743b7a8a2d7687671159c0e4"


def centers_for_lanes(dataset, tracks, meta):
    rows = []
    if dataset == "highd":
        upper = sorted(map(float, meta.upperLaneMarkings.split(";")))
        lower = sorted(map(float, meta.lowerLaneMarkings.split(";")))
        for edges, start, direction in [(upper, 2, -1), (lower, len(upper)+2, 1)]:
            for lane, (a, b) in enumerate(zip(edges[:-1], edges[1:]), start):
                rows.append((direction, lane, (a+b)/2, "official_markings"))
    else:
        # Give each observed vehicle equal weight in each lane.
        med = tracks[tracks.lane > 0].groupby(["lane", "id"]).y_obs.median().groupby("lane").median()
        rows = [(1, int(lane), float(y), "median_vehicle_lane_center") for lane, y in med.items()]
    return pd.DataFrame(rows, columns=["direction", "lane", "center_y_m", "source"])


def tick_crossings(y, edge):
    return np.flatnonzero((y[:-1] < edge) & (y[1:] >= edge)) + 1


def phases_from_lanes(sign_y, sign_v, switch, source_center, target_center, width):
    # The positive and negative extrema of Jiao's normalized wavelet lie at
    # the two lane-center offsets of one-third of vehicle width.
    direction = np.sign(target_center-source_center)
    y = direction * sign_y
    v = direction * sign_v
    a = direction*source_center + width/3
    b = direction*target_center - width/3
    if b <= a:
        return None, None, "lane_centers_too_close"
    s = tick_crossings(y, a)
    stop = tick_crossings(y, b)
    s = s[(s <= switch) & (v[s] >= 0)]
    stop = stop[(stop >= switch) & (v[stop] >= 0)]
    before = int(s[-1]) if len(s) else None
    after = int(stop[0]) if len(stop) else None
    if before is not None and after is not None and after > before:
        return before, after, "complete_lateral_phase"
    if before is None and after is None:
        return before, after, "unconfirmed_lateral_phase"
    return before, after, "partial_lateral_phase"


class PairRoster:
    def __init__(self, tracks, lane_table, dataset, rec, site):
        self.data = tracks
        self.dataset, self.rec, self.site = dataset, rec, site
        for name in ["id", "tick", "lane", "lead", "rear", "direction", "x", "y", "vy", "width"]:
            setattr(self, name, tracks[name].to_numpy())
        self.base = int(self.id.max())+1
        codes = self.tick.astype(np.int64)*self.base+self.id
        self.order = np.argsort(codes)
        self.codes = codes[self.order]
        self.bounds = segment_bounds(self.id, self.tick)
        self.lanes = {(int(z.direction), int(z.lane)): z.center_y_m for z in lane_table.itertuples()}
        self.lane_orders = {
            d: list(lane_table[lane_table.direction.eq(d)].sort_values("center_y_m").lane)
            for d in lane_table.direction.unique()
        }
        self.lc_active = np.zeros(len(self.tick), dtype=bool)
        self.specs = []
        self.maneuvers = []
        self.e_idx, self.t_idx, self.phase, self.i_id = [], [], [], []

    def at(self, ids, ticks):
        key = np.asarray(ticks, dtype=np.int64)*self.base+ids
        k = np.searchsorted(self.codes, key)
        index = np.minimum(k, len(self.codes)-1)
        return np.where((ids > 0) & (ids < self.base) & (self.codes[index] == key), self.order[index], -1)

    def role(self, idx, front):
        source_id = (self.lead if front else self.rear)[idx]
        j = int(self.at(source_id, self.tick[idx]))
        sg = self.direction[idx] * (1 if front else -1)
        if j >= 0 and self.id[j] != self.id[idx] and self.direction[j] == self.direction[idx]:
            if self.lane[j] == self.lane[idx] and sg*(self.x[j]-self.x[idx]) > 0:
                return int(source_id), "recorded_neighbor"
        k, l = np.searchsorted(self.codes, self.base*np.array([self.tick[idx], self.tick[idx]+1], np.int64))
        rows = self.order[k:l]
        dx = sg*(self.x[rows]-self.x[idx])
        ok = (rows != idx) & (self.direction[rows] == self.direction[idx]) & (self.lane[rows] == self.lane[idx]) & (dx > 0)
        return (int(self.id[rows[ok][np.argmin(dx[ok])]]), "same_lane_nearest_in_frame") if ok.any() else (0, "unobserved")

    def add(self, ei, ti, active, scene, role, maneuver, role_source):
        if not len(ei):
            return
        i = len(self.specs)+1
        self.specs.append({
            "dataset": self.dataset, "recording_id": self.rec, "site_group": self.site, "interaction_id": i,
            "event_type": SCENES[scene], "target_role": role, "role_source": role_source,
            "maneuver_id": maneuver, "ego_id": int(self.id[ei[0]]), "target_id": int(self.id[ti[0]]),
            "first_tick": int(self.tick[ei[0]]), "last_tick": int(self.tick[ei[-1]]),
            "n_synchronous_frames": len(ei), "n_active_frames": int(active.sum()),
        })
        self.e_idx.append(ei)
        self.t_idx.append(ti)
        self.phase.append(active)
        self.i_id.append(np.full(len(ei), i, dtype=np.int32))

    def add_lane_changes(self):
        changes = np.flatnonzero((self.id[:-1] == self.id[1:]) & (np.diff(self.tick) == 1)
                                 & (self.lane[:-1] != self.lane[1:]))+1
        groups = np.searchsorted(self.bounds, changes, side="right")-1
        ranges = np.r_[0, np.flatnonzero(np.diff(groups) != 0)+1, len(groups)]
        for g, stop in zip(ranges[:-1], ranges[1:]):
            if stop <= g:
                continue
            k = groups[g]
            low, high = self.bounds[k:k+2]
            c = changes[g:stop]
            separators = np.r_[low, (c[:-1]+c[1:])//2, high]
            for z, (a, b) in zip(c, zip(separators[:-1], separators[1:])):
                a, b, z = int(a), int(b), int(z)
                kind = len(self.maneuvers)+1
                la, lb, sign = int(self.lane[z-1]), int(self.lane[z]), int(self.direction[z])
                lane_order = self.lane_orders.get(sign, [])
                row = {
                    "dataset": self.dataset, "recording_id": self.rec, "maneuver_id": kind,
                    "actor_id": int(self.id[z]), "source_lane": la, "target_lane": lb,
                    "lane_switch_tick": int(self.tick[z]), "context_first_tick": int(self.tick[a]),
                    "context_last_tick": int(self.tick[b-1]), "phase_start_tick": np.nan, "phase_end_tick": np.nan,
                }
                self.maneuvers.append(row)
                if la not in lane_order or lb not in lane_order or abs(lane_order.index(la)-lane_order.index(lb)) != 1:
                    row["phase_status"] = "assignment_not_confirmed_adjacent"
                    continue
                start, finish, status = phases_from_lanes(
                    self.y[a:b], self.vy[a:b], z-a, self.lanes[sign,la], self.lanes[sign,lb], float(self.width[z]),
                )
                row["phase_status"] = status
                if start is not None:
                    row["phase_start_tick"] = int(self.tick[a+start])
                if finish is not None:
                    row["phase_end_tick"] = int(self.tick[a+finish])
                actor = np.arange(a, b, dtype=np.int32)
                active = np.zeros(len(actor), dtype=bool)
                if status == "complete_lateral_phase":
                    active[start:finish+1] = True
                    self.lc_active[actor[active]] = True
                roles = [
                    (z-1, True, 1, "original_front", False),
                    (z-1, False, 1, "original_rear", False),
                    (z, True, 1, "target_front", False),
                    (z, False, 2, "incoming_vehicle", True),
                ]
                used = set()
                for ix, front, s, name, reverse in roles:
                    target_id, source = self.role(ix, front)
                    if not target_id or target_id in used:
                        continue
                    used.add(target_id)
                    target = self.at(target_id, self.tick[actor])
                    synced = np.flatnonzero(target >= 0)
                    # Split at any missing opponent frame, preserving independently observable portions.
                    edges = np.r_[0, np.flatnonzero(np.diff(synced) != 1)+1, len(synced)]
                    for l, h in zip(edges[:-1], edges[1:]):
                        take = synced[l:h]
                        subject, other = actor[take], target[take]
                        if reverse:
                            subject, other = other, subject
                        self.add(subject, other, active[take], s, name, kind, source)

    def add_following(self):
        target = self.at(self.lead, self.tick)
        j = np.maximum(target, 0)
        active = (target>=0) & (self.id != self.id[j]) & (self.lane > 0) & (self.lane == self.lane[j]) & (
            self.direction == self.direction[j]) & (self.direction*(self.x[j]-self.x) > 0
        ) & ~self.lc_active & ~self.lc_active[j]
        selected = np.flatnonzero(active)
        if not len(selected):
            return
        t = target[selected]
        broken = (np.diff(selected) != 1) | (np.diff(self.tick[selected]) != 1) | (
            np.diff(self.id[selected]) != 0
        ) | (np.diff(self.id[t]) != 0) | (np.diff(self.lane[selected]) != 0)
        ends = np.r_[0, np.flatnonzero(broken)+1, len(selected)]
        for lo, hi in zip(ends[:-1], ends[1:]):
            self.add(selected[lo:hi], t[lo:hi], np.ones(hi-lo, dtype=bool), 0, "preceding_vehicle", 0,
                     "same_lane_recorded_preceding")

    def result(self):
        self.add_lane_changes()
        self.add_following()
        if not self.e_idx:
            return pd.DataFrame(self.specs), pd.DataFrame(self.maneuvers), pd.DataFrame()
        i, j = np.concatenate(self.e_idx), np.concatenate(self.t_idx)
        z = frame_features(self.data, i, j)
        z.insert(0, "interaction_id", np.concatenate(self.i_id))
        z.insert(1, "active_phase", np.concatenate(self.phase))
        return pd.DataFrame(self.specs), pd.DataFrame(self.maneuvers), z


@njit(cache=False)
def projected_ttc(ego, other):
    n = len(ego)
    result = np.full(n, np.inf, dtype=np.float32)
    for i in range(n):
        a = ego[i]
        b = other[i]
        c1, s1 = np.cos(a[4]), np.sin(a[4])
        c2, s2 = np.cos(b[4]), np.sin(b[4])
        x, y = b[0]-a[0], b[1]-a[1]
        vx, vy = b[2]-a[2], b[3]-a[3]
        start, end = 0., np.inf
        for ux, uy in [(c1,s1), (-s1,c1), (c2,s2), (-s2,c2)]:
            radius = .5 * (a[5]*abs(c1*ux+s1*uy) + a[6]*abs(-s1*ux+c1*uy)
                        + b[5]*abs(c2*ux+s2*uy) + b[6]*abs(-s2*ux+c2*uy))
            sep, vel = x*ux+y*uy, vx*ux+vy*uy
            if abs(vel) < 1e-7:
                if abs(sep) > radius:
                    end = -1.
                    break
            else:
                t1, t2 = (-radius-sep)/vel, (radius-sep)/vel
                start = max(start, min(t1,t2))
                end = min(end, max(t1,t2))
                if start > end:
                    break
        if start <= end:
            result[i] = start
    return result


def frame_features(tracks, a, b):
    pieces = []
    cols = ["x", "y", "vx", "vy", "heading", "length", "width"]
    state = tracks[cols].to_numpy()
    obs = tracks[["x_obs", "y_obs"]].to_numpy()
    acc = tracks[["ax", "ay"]].to_numpy()
    uncertainty = tracks.vx_sd.to_numpy()
    road_direction = tracks.direction.to_numpy()
    tick = tracks.tick.to_numpy()
    for start in range(0, len(a), 175_000):
        i, j = a[start:start+175_000], b[start:start+175_000]
        e, o = state[i], state[j]
        r = o[:, :2]-e[:, :2]
        v = e[:, 2:4]-o[:, 2:4]
        s = np.hypot(r[:,0], r[:,1])
        dv = np.hypot(v[:,0], v[:,1])
        heading = np.column_stack([np.cos(e[:, 4]), np.sin(e[:, 4])])
        direction = np.where(dv[:,None]>1e-8, v/np.maximum(dv[:,None], 1e-8), heading)
        rx = direction[:,1]*r[:,0] - direction[:,0]*r[:,1]
        ry = direction[:,0]*r[:,0] + direction[:,1]*r[:,1]
        va = np.sum(e[:, 2:4]**2, axis=1)
        vb = np.sum(o[:, 2:4]**2, axis=1)
        gap = np.abs(r)-.5*(e[:,5:7]+o[:,5:7])
        gap_obs = np.abs(obs[j]-obs[i])-.5*(e[:,5:7]+o[:,5:7])
        result = {
            "tick": tick[i], "length_i": e[:,5], "length_j": o[:,5],
            "hx_j": np.sin(e[:,4]-o[:,4]), "hy_j": np.cos(o[:,4]-e[:,4]),
            "delta_v": dv, "delta_v2": dv**2, "speed_i2": va, "speed_j2": vb,
            "acc_i": np.sum(acc[i]*heading,axis=1), "rho": np.arctan2(ry,rx),
            "s_center_m": s, "axis_gap_m": np.linalg.norm(np.maximum(gap,0),axis=1),
            "raw_axis_gap_m": np.linalg.norm(np.maximum(gap_obs,0),axis=1),
            "rotated_gap_m": rotated_box_gap(e,o).astype(np.float32),
            "longitudinal_gap_m": gap[:,0], "lateral_gap_m": gap[:,1],
            "longitudinal_closing_mps": np.sign(r[:,0])*v[:,0],
            "lateral_closing_mps": np.sign(r[:,1])*v[:,1],
            "distance_closing_mps": np.sum(r*v,axis=1)/np.maximum(s,1e-8),
            "ttc_2d_s": projected_ttc(e,o),
            "ego_along_speed_mps": e[:,2]*road_direction[i],
            "ego_along_acc_mps2": acc[i,0]*road_direction[i],
            "ego_along_speed_sd_mps": uncertainty[i],
        }
        pieces.append(pd.DataFrame({k:np.asarray(val).astype(np.float32 if k!="tick" else np.int32)
                                    for k,val in result.items()}))
    return pd.concat(pieces, ignore_index=True)


FIT_ROWS_PER_RECORDING_AND_SCENE = 3000
MODEL_OPTIONS = [(1,0.), (12,.18), (12,.45), (36,.18), (36,.45)]
REF_TAIL_P = -np.expm1(np.log(0.5)/REF_INTENSITY)


def features(d):
    x = d[FEATURES[:-1]].to_numpy(np.float32)
    rho = d.rho.to_numpy()
    return np.column_stack([x, np.sin(rho), np.cos(rho)])


@njit(cache=False)
def blend_node(i, row, child_l, child_r, split, threshold, band, mean, second, count):
    f = split[i]
    if f < 0:
        return mean[i], second[i], count[i]
    h = band[f]
    t = threshold[i]
    v = row[f]
    if v <= t-h:
        return blend_node(child_l[i], row, child_l, child_r, split, threshold, band, mean, second, count)
    if v >= t+h:
        return blend_node(child_r[i], row, child_l, child_r, split, threshold, band, mean, second, count)
    w = (v-t+h)/(2*h)
    w = w*w*(3-2*w)
    a, b, c = blend_node(child_l[i], row, child_l, child_r, split, threshold, band, mean, second, count)
    d, e, fcount = blend_node(child_r[i], row, child_l, child_r, split, threshold, band, mean, second, count)
    return a+w*(d-a), b+w*(e-b), c+w*(fcount-c)


@njit(cache=False)
def blend_parameters(x, child_l, child_r, split, threshold, band, mean, second, count):
    out = np.empty((len(x),3))
    for i, row in enumerate(x):
        a,b,c = blend_node(0,row,child_l,child_r,split,threshold,band,mean,second,count)
        out[i,0],out[i,1],out[i,2] = a,np.sqrt(max(b-a*a,1e-6)),c
    return out


class ProximityModel:
    """Conditional lognormal moments interpolated continuously across motion contexts."""
    def __init__(self, x, y, leaves, smoothing):
        self.tree = None
        spread = np.quantile(x,.95,axis=0)-np.quantile(x,.05,axis=0)
        self.scale = np.maximum(spread, 1e-5)
        self.smoothing = smoothing
        if leaves > 1:
            self.tree = DecisionTreeRegressor(
                max_leaf_nodes=leaves, min_samples_leaf=max(40,len(y)//4000),random_state=131,
            ).fit(x,y)
        groups = self.tree.apply(x) if self.tree is not None else np.zeros(len(x),dtype=int)
        nodes = self.tree.tree_.node_count if self.tree is not None else 1
        self.count = np.bincount(groups,minlength=nodes).astype(float)
        safe = np.maximum(self.count,1)
        self.mean = np.bincount(groups,weights=y,minlength=nodes)/safe
        self.second = np.bincount(groups,weights=y*y,minlength=nodes)/safe

    def parameters(self, x, smoothing=None):
        if self.tree is None:
            mu = np.full(len(x),self.mean[0])
            return mu,np.full(len(x),np.sqrt(max(self.second[0]-self.mean[0]**2,1e-6))),np.full(len(x),self.count[0])
        t = self.tree.tree_
        band = np.maximum(self.scale*(smoothing if smoothing is not None else self.smoothing),1e-7)
        return blend_parameters(x,t.children_left,t.children_right,t.feature,t.threshold,band,
                                self.mean,self.second,self.count).T


class BrakeReference:
    def __init__(self, speed, acc):
        # Use speed quartiles estimated from training recordings only.
        self.edges = np.unique(np.quantile(speed, [0.25,0.50,0.75]))
        groups = np.searchsorted(self.edges, speed, side="right")
        self.samples = [np.sort(acc[groups==k]) for k in range(len(self.edges)+1)]

    def predict(self, speed, acc):
        out = np.full(len(acc), np.nan)
        groups = np.searchsorted(self.edges, speed, side="right")
        for i, x in enumerate(self.samples):
            take = groups == i
            if len(x):
                out[take] = (np.searchsorted(x, acc[take], side="right")+.5)/(len(x)+1)
        return out


def fold_choice(x, y, group):
    outer_groups = len(np.unique(group))
    if outer_groups < 2:
        return 12,.45,np.empty(0),np.nan
    folds = list(GroupKFold(n_splits=min(2,outer_groups)).split(x,y,group))
    loss = {k:np.empty(len(y)) for k in MODEL_OPTIONS}
    probs = {k:np.empty(len(y)) for k in MODEL_OPTIONS}
    for train,test in folds:
        trees = {u:ProximityModel(x[train],y[train],u,.45) for u in sorted({k[0] for k in MODEL_OPTIONS})}
        for k in MODEL_OPTIONS:
            a,b,_ = trees[k[0]].parameters(x[test],k[1])
            z = (y[test]-a)/b
            probs[k][test] = ndtr(z)
            loss[k][test] = .5*z*z+np.log(b)
    k = min(MODEL_OPTIONS,key=lambda u:float(np.mean(loss[u])))
    return k[0],k[1],np.sort(probs[k]),float(np.mean(loss[k]))


def calibration_knots(ranks):
    if not len(ranks):
        return np.empty(0),np.empty(0)
    val,i,c = np.unique(ranks,return_index=True,return_counts=True)
    prob = (i+.5*c+.5)/(len(ranks)+1)
    if val[0]>0:
        val,prob = np.r_[0.,val],np.r_[.5/(len(ranks)+1),prob]
    if val[-1]<1:
        val,prob = np.r_[val,1.],np.r_[prob,1-.5/(len(ranks)+1)]
    return val,prob


def train_models(cal):
    models, quality, membership = {}, [], []
    for (dataset, scene), d in cal.groupby(["dataset", "scene"]):
        x = features(d)
        y = np.log(np.maximum(d.s_center_m.to_numpy(np.float64), 1e-5))
        labels = d.recording_id.to_numpy()
        a = d.ego_along_acc_mps2.to_numpy()
        speed = d.ego_along_speed_mps.to_numpy()
        n_groups = len(set(labels))
        if n_groups < 2:
            print(f"No cross-fitted score for {dataset}/{SCENES[scene]}: reference has one recording.", flush=True)
            continue
        n_outer = min(5, n_groups) if dataset=="highd" else min(3,n_groups)
        for fold, (train, test) in enumerate(GroupKFold(n_splits=n_outer).split(x,y,labels), 1):
            width, bandwidth, ranks, val_loss = fold_choice(x[train],y[train],labels[train])
            tree = ProximityModel(x[train],y[train],width,bandwidth)
            brake = BrakeReference(speed[train], a[train])
            holdout = sorted(set(labels[test]))
            ref = sorted(set(labels[train]))
            for rec in holdout:
                assert rec not in ref
                models[(dataset,int(scene),rec)] = (tree,calibration_knots(ranks),brake)
                membership.append((dataset,SCENES[scene],rec,fold,";".join(ref)))
            p, prob, _, mu, sd, _ = predict(tree, calibration_knots(ranks), x[test], y[test])
            quality.append({
                "dataset": dataset, "event_type": SCENES[scene], "fold": fold,
                "holdout_recordings": ";".join(holdout), "training_recordings": ";".join(ref),
                "n_training_frames": len(train), "n_holdout_frames": len(test),
                "tree_max_leaves": width, "smoothing_bandwidth_fraction": bandwidth, "inner_negative_log_likelihood": val_loss,
                "heldout_negative_log_likelihood": float(np.mean(.5*((y[test]-mu)/sd)**2+np.log(sd))),
                "heldout_log_distance_rmse": float(np.sqrt(np.mean((y[test]-mu)**2))),
                "reference_tail_p": REF_TAIL_P,
                "holdout_fraction_log_normal_tail": float((p<REF_TAIL_P).mean()),
                "holdout_fraction_calibrated_tail": float((prob<REF_TAIL_P).mean()),
            })
    return models, pd.DataFrame(quality), pd.DataFrame(membership, columns=[
        "dataset","event_type","holdout_recording","fold","train_recordings",
    ])


def predict(model, ranks, x, y):
    mean, sigma, support = model.parameters(x)
    p = ndtr((y-mean)/sigma)
    points, levels = ranks
    corrected = np.interp(p,points,levels) if len(points) else np.clip(p,1e-10,1-1e-10)
    intensity = np.maximum(np.log(.5)/np.log1p(-corrected), 1.)
    return p, corrected, intensity, mean, sigma, support


def for_calibration(f, dataset, rec):
    frames = f[f.active_phase & (f.tick%OUTPUT_HZ==0)]
    result = []
    for scene, x in frames.groupby("scene"):
        if len(x)>FIT_ROWS_PER_RECORDING_AND_SCENE:
            gen = np.random.default_rng(131 + sum(map(ord,rec)) + int(scene)*73)
            x = x.iloc[np.sort(gen.choice(len(x), FIT_ROWS_PER_RECORDING_AND_SCENE, replace=False))]
        z = x[[*FEATURES, "s_center_m", "ego_along_speed_mps", "ego_along_acc_mps2"]].copy()
        z["dataset"], z["recording_id"], z["scene"] = dataset, rec, int(scene)
        result.append(z)
    return pd.concat(result, ignore_index=True) if result else pd.DataFrame()


def score_frames(f, dataset, rec, models):
    columns = ["proximity_p_lognormal", "proximity_p_calibrated", "conflict_intensity_n50",
               "log_proximity_mean", "log_proximity_sd", "context_training_support", "decel_tail_p"]
    for name in columns:
        f[name] = np.full(len(f), np.nan, dtype=np.float32)
    for scene in range(len(SCENES)):
        take = f.scene.eq(scene)
        key = (dataset,scene,rec)
        if key not in models or not take.any():
            continue
        x = f.loc[take]
        tree,ranks,brake = models[key]
        y = np.log(np.maximum(x.s_center_m.to_numpy(np.float64),1e-5))
        metrics = predict(tree,ranks,features(x),y)
        p_brake = brake.predict(x.ego_along_speed_mps.to_numpy(),x.ego_along_acc_mps2.to_numpy())
        f.loc[take, columns] = np.column_stack([*metrics,p_brake]).astype(np.float32)
    return f


def true_runs(mask):
    change = np.flatnonzero(np.diff(np.r_[False,mask,False]))
    return list(zip(change[::2],change[1::2]))


def run_length(mask):
    return max((b-a for a,b in true_runs(mask)), default=0)


def summarize_segments(roster, f):
    close = f.distance_closing_mps.to_numpy()
    ttc = f.ttc_2d_s.to_numpy()
    gap = f.rotated_gap_m.to_numpy()
    raw_gap = f.raw_axis_gap_m.to_numpy()
    axis_gap = f.axis_gap_m.to_numpy()
    n = f.conflict_intensity_n50.to_numpy()
    tick = f.tick.to_numpy()
    act = f.active_phase.to_numpy()
    speed = f.ego_along_speed_mps.to_numpy()
    v_sd = f.ego_along_speed_sd_mps.to_numpy()
    acc = f.ego_along_acc_mps2.to_numpy()
    p_break = f.decel_tail_p.to_numpy()
    edges = np.r_[0,np.cumsum(roster.n_synchronous_frames.to_numpy())]
    rarity, responses, flags = [], [], []
    for off, end, r in zip(edges[:-1],edges[1:],roster.itertuples()):
        valid = np.flatnonzero(act[off:end])
        e = {"dataset":r.dataset,"recording_id":r.recording_id,"interaction_id":r.interaction_id,
             "event_type":r.event_type,"ego_id":r.ego_id,"target_id":r.target_id,"maneuver_id":r.maneuver_id}
        detail = dict(e)
        for level in REPORT_LEVELS:
            detail[f"peak_n_gt_{int(level)}"] = False
            detail[f"longest_run_n_gt_{int(level)}_frames"] = 0
        detail.update(any_rarity_segment=False, any_rarity_with_2d_ttc=False,
                      any_ordered_deceleration=False, valid_reference_10_frames=False,
                      valid_reference_ttc_10_frames=False, intensity_peak=np.nan,
                      min_ttc_2d_during_phase_s=np.nan)
        if len(valid) == 0:
            flags.append(detail)
            continue
        scored = act[off:end] & np.isfinite(n[off:end])
        if scored.any():
            vals = n[off:end][scored]
            detail["intensity_peak"] = float(vals.max())
            for level in REPORT_LEVELS:
                mask = scored & (n[off:end] > level)
                detail[f"peak_n_gt_{int(level)}"] = bool(mask.any())
                detail[f"longest_run_n_gt_{int(level)}_frames"] = run_length(mask)
        actual = act[off:end] & (ttc[off:end]<REF_TTC)
        detail["min_ttc_2d_during_phase_s"] = float(np.min(ttc[off+valid]))
        detail["valid_reference_ttc_10_frames"] = run_length(actual) >= REF_N_FRAMES
        main = scored & (n[off:end]>REF_INTENSITY)
        detail["valid_reference_10_frames"] = run_length(main) >= REF_N_FRAMES
        phases = true_runs(main)
        motion_safe = (close[off:end]<=0) & (ttc[off:end]>=REF_TTC)
        for position, (l,h) in enumerate(phases):
            i,j = off+l, off+h
            peak = i+int(np.argmax(n[i:j]))
            minimum = i+int(np.argmin(gap[i:j]))
            approach_support = (close[i:j]>0) & (ttc[i:j]>0) & (ttc[i:j]<REF_TTC)
            start_seen = l>0 and scored[l-1]
            relief = h<len(main) and scored[h]
            until = phases[position+1][0] if position+1<len(phases) else len(main)
            motion_recovery_tick = np.nan
            if relief:
                # Require two synchronized observations of the pair opening or holding
                # its distance with no projected overlap inside the reference horizon.
                available = motion_safe[h:until]
                hits = np.flatnonzero(available[:-1] & available[1:])
                if len(hits):
                    motion_recovery_tick = int(tick[j+hits[0]])
            rarity.append(dict(e, start_tick=int(tick[i]), last_tight_tick=int(tick[j-1]),
                               recovery_tick=int(tick[j]) if relief else np.nan,
                               motion_recovery_tick=motion_recovery_tick,
                               n_frames=h-l, onset_observed=bool(start_seen), recovery_observed=bool(relief),
                               motion_recovery_observed=bool(np.isfinite(motion_recovery_tick)),
                               intensity_peak=float(n[peak]), peak_tick=int(tick[peak]),
                               min_rotated_gap_m=float(gap[minimum]), min_rotated_gap_tick=int(tick[minimum]),
                               min_reconstructed_axis_gap_m=float(np.min(axis_gap[i:j])),
                               min_raw_axis_gap_m=float(np.min(raw_gap[i:j])),
                               min_ttc_2d_s=float(np.min(ttc[i:j])), approach_and_ttc_below_4_2=bool(approach_support.any()),
                               reference_10_frames=bool(h-l>=REF_N_FRAMES)))
            detail["any_rarity_segment"] = True
            detail["any_rarity_with_2d_ttc"] |= bool(approach_support.any())
        for l,h in true_runs(act[off:end] & (acc[off:end]<0)):
            i,j = off+l,off+h
            # The speed must fall materially during an actually observed deceleration.
            stop = min(j, end-1)
            p = p_break[i:j]
            if not np.isfinite(p).all() or p.min()>REF_TAIL_P or stop<=i:
                continue
            delta = speed[i]-speed[stop]
            uncertainty = 2*np.hypot(v_sd[i],v_sd[stop])
            if delta <= uncertainty:
                continue
            before = np.max(close[max(off,i-1):i+1])
            if before <= 0 or close[stop] >= before:
                continue
            k = i+int(np.argmin(acc[i:j]))
            responses.append(dict(e, start_tick=int(tick[i]), last_deceleration_tick=int(tick[j-1]),
                                  min_acc_tick=int(tick[k]), min_ego_acc_mps2=float(acc[k]),
                                  min_acceleration_tail_p=float(p.min()), speed_drop_mps=float(delta),
                                  speed_drop_2sd_mps=float(uncertainty), closing_at_onset_mps=float(before),
                                  closing_at_end_mps=float(close[stop]), onset_observed=bool(l>0 and act[i-1]),
                                  recovery_observed=bool(j<end and act[j])))
            detail["any_ordered_deceleration"] = True
        flags.append(detail)
    return pd.DataFrame(rarity), pd.DataFrame(responses), pd.DataFrame(flags)


def csv(frame, where, filename):
    frame.to_csv(where/filename, index=False, encoding="utf-8-sig")


def parq(frame, where):
    temp = where.with_suffix(".tmp")
    frame.to_parquet(temp, index=False, compression="snappy", version="1.0", data_page_version="1.0")
    os.replace(temp,where)


def stem(dataset, rec):
    return dataset+"_"+rec+".parquet"


def plot_cases(root, intervals):
    if intervals.empty:
        return
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    selection = []
    for name in SCENES:
        z = intervals[intervals.event_type.eq(name)]
        if name=="FrontCutIn" and z.dataset.eq("highd").any():
            z = z[z.dataset.eq("highd")]
        if name!="FrontCutIn" and z.dataset.eq("ngsim").any():
            z = z[z.dataset.eq("ngsim")]
        if not z.empty:
            typical = (z.intensity_peak-z.intensity_peak.median()).abs()/max(z.intensity_peak.median(),1)
            typical += (z.duration_entry_to_recovery_s-z.duration_entry_to_recovery_s.median()).abs() / max(z.duration_entry_to_recovery_s.median(),.1)
            selection.append(z.loc[typical.idxmin()])
    if not selection:
        return
    plt.rcParams.update({"font.family":["Microsoft YaHei","DejaVu Sans"],"axes.unicode_minus":False})
    fig, panels = plt.subplots(2,len(selection),figsize=(5.2*len(selection),6.2),squeeze=False,sharex="col")
    titles = {"CarFollowing":"跟车","LaneChange":"换道","FrontCutIn":"前车切入"}
    for j,z in enumerate(selection):
        frame = pd.read_parquet(root/"pair_frames"/stem(z.dataset,z.recording_id),
                                filters=[("interaction_id","==",z.interaction_id)])
        context = 2*OUTPUT_HZ
        limits = (frame.tick>=z.start_tick-context)&(frame.tick<=z.motion_recovery_tick+context)
        q=frame[limits]
        time=(q.tick-z.start_tick)/OUTPUT_HZ
        relief=(z.recovery_tick-z.start_tick)/OUTPUT_HZ
        opened=(z.motion_recovery_tick-z.start_tick)/OUTPUT_HZ
        for ax in panels[:,j]:
            ax.axvspan(0,relief,color="#E6F1F0",zorder=0)
            ax.axvline(0,color="#85909A",linewidth=1.0)
            ax.axvline(relief,color="#85909A",linewidth=1.0)
            ax.axvline(opened,color="#775193",linewidth=1.2,linestyle="--",label="运动缓解")
            ax.grid(axis="y",alpha=.25)
            ax.spines[["top","right"]].set_visible(False)
        a,b=panels[:,j]
        a.set_title(f"{titles[z.event_type]}  |  {'highD' if z.dataset=='highd' else 'NGSIM'}",loc="left")
        a.plot(time,q.conflict_intensity_n50.where(q.active_phase),color="#098377",linewidth=1.9)
        a.axhline(REF_INTENSITY,color="#A35545",linewidth=1.2,linestyle=":",label="文献参考 n = 17")
        a.set_yscale("log")
        a.legend(fontsize=9)
        b.plot(time,q.raw_axis_gap_m,color="#6D8493",linewidth=1.3,label="原始净距")
        b.plot(time,q.axis_gap_m,color="#286790",linewidth=1.65,label="重构净距")
        b.set_xlabel("距冲突候选段开始的时间 (s)")
        b.legend(fontsize=9)
    panels[0,0].set_ylabel("相对冲突强度 n（对数坐标）")
    panels[1,0].set_ylabel("道路轴对齐车身净距 (m)")
    fig.suptitle("真实车辆对中接近程度的形成与缓解",fontsize=16)
    fig.tight_layout(rect=[0,0,1,.94])
    fig.savefig(root/"contextual_conflict_examples.png",dpi=165)
    plt.close(fig)
    csv(pd.DataFrame(selection),root,"example_index.csv")


def complete_evolution_segments(geometry):
    if geometry.empty:
        return geometry.copy()
    out = geometry[geometry.onset_observed & geometry.recovery_observed & geometry.motion_recovery_observed].copy()
    out["duration_entry_to_score_exit_s"] = (out.recovery_tick-out.start_tick)/OUTPUT_HZ
    out["duration_entry_to_recovery_s"] = (out.motion_recovery_tick-out.start_tick)/OUTPUT_HZ
    out["age_of_intensity_peak_s"] = (out.peak_tick-out.start_tick)/OUTPUT_HZ
    return out


def summarize_counts(pairs, geo, responses, rarity):
    rows = []
    for (dataset, scene), q in pairs.groupby(["dataset","event_type"]):
        g = geo[geo.dataset.eq(dataset)&geo.event_type.eq(scene)]
        d = responses[responses.dataset.eq(dataset)&responses.event_type.eq(scene)] if not responses.empty else responses
        r = rarity[rarity.dataset.eq(dataset)&rarity.event_type.eq(scene)] if not rarity.empty else rarity
        selected = {
            "dataset":dataset, "event_type":scene, "n_synchronous_interactions":len(q),
            "n_interactions_with_analyzable_phase":int(q.n_active_frames.gt(0).sum()),
            "n_frame_records":int(q.n_synchronous_frames.sum()),
            "n_scored_interactions":int(q.intensity_peak.notna().sum()),
            "n_ref17_segments_all_lengths":len(r), "n_ref17_interactions_with_at_least_10_frames":int(
                q.valid_reference_10_frames.sum()),
            "n_ttc_interactions_with_at_least_10_frames":int(q.valid_reference_ttc_10_frames.sum()),
            "n_geometry_supported_segments":len(g),
            "n_geometry_supported_interactions":len(g[["recording_id","interaction_id"]].drop_duplicates()),
            "n_geometry_segments_observed_start_and_recovery":len(complete_evolution_segments(g)),
            "n_ordered_deceleration_segments":len(d),
            "n_ordered_deceleration_interactions":int(q.any_ordered_deceleration.sum()),
        }
        for level in REPORT_LEVELS:
            selected[f"n_interactions_with_10_frames_n_gt_{int(level)}"] = int(
                q[f"longest_run_n_gt_{int(level)}_frames"].ge(REF_N_FRAMES).sum())
        rows.append(selected)
    return pd.DataFrame(rows)


def run(highd, ngsim, output, recording_ids=()):
    jobs = recordings_in(highd,ngsim)
    if recording_ids:
        jobs=[j for j in jobs if j[1] in recording_ids]
    if not jobs:
        raise ValueError("No selected original recordings.")
    output.mkdir(parents=True,exist_ok=False)
    for path in ["trajectory_frames","pair_frames"]:
        (output/path).mkdir()
    training, audited, maneuvers, lane_geometry, tasks = [],[],[],[],[]
    print(f"Reconstructing {len(jobs)} recordings.",flush=True)
    for k,(dataset,rec,site,source) in enumerate(jobs,1):
        t, header, quality = reconstruct(dataset,source)
        centers = centers_for_lanes(dataset,t,header)
        lane_geometry.append(centers.assign(dataset=dataset,recording_id=rec))
        e,l,f = PairRoster(t,centers,dataset,rec,site).result()
        key = stem(dataset,rec)
        parq(t,output/"trajectory_frames"/key)
        if len(l):
            maneuvers.append(l)
        audited.append(dict(quality,dataset=dataset,recording_id=rec,site_group=site,source_file=str(source),
                            n_interactions=len(e),n_native_lane_switch_maneuvers=len(l)))
        if len(f):
            f["scene"] = e.event_type.map(dict(zip(SCENES,range(len(SCENES))))).to_numpy()[f.interaction_id-1].astype(np.uint8)
            parq(f,output/"pair_frames"/key)
            training.append(for_calibration(f,dataset,rec))
            tasks.append((dataset,rec,e))
        print(f"[reconstruction {k}/{len(jobs)}] {dataset}/{rec}: {len(t)} synchronized vehicle frames, "
              f"{len(e)} interactions, {len(l)} lane-switch records",flush=True)
        del t,f
    if not training:
        raise ValueError("No related vehicles with synchronous records.")
    A = pd.DataFrame(audited)
    csv(A,output,"reconstruction_audit.csv")
    csv(pd.concat(lane_geometry,ignore_index=True),output,"lane_centers.csv")
    csv(pd.concat(maneuvers,ignore_index=True) if maneuvers else pd.DataFrame(),
        output,"lane_change_maneuvers.csv")
    finish(output, tasks, training, A, len(jobs), recording_ids)


def score_archive(output):
    # Refit the reference without repeating the reconstruction of the original positions.
    # The base index preserves the stored shard ordering and excludes previous scores.
    keys = ["dataset","recording_id","site_group","interaction_id","event_type","target_role",
            "role_source","maneuver_id","ego_id","target_id","first_tick","last_tick",
            "n_synchronous_frames","n_active_frames"]
    roster = pd.read_csv(output/"interaction_index.csv",dtype={"recording_id":str},usecols=keys)
    audited = pd.read_csv(output/"reconstruction_audit.csv",dtype={"recording_id":str})
    old = json.loads((output/"run_manifest.json").read_text(encoding="utf-8"))
    fields = ["active_phase","tick","scene",*FEATURES,"s_center_m","ego_along_speed_mps","ego_along_acc_mps2"]
    tasks, training = [], []
    for (dataset,rec), entries in roster.groupby(["dataset","recording_id"],sort=False):
        tasks.append((dataset,rec,entries))
        frames = pd.read_parquet(output/"pair_frames"/stem(dataset,rec),columns=fields)
        training.append(for_calibration(frames,dataset,rec))
    finish(output, tasks, training, audited, len(audited), old["recording_filter"])


def finish(output, tasks, training, A, source_recordings, recording_ids):
    models, eval_, splits = train_models(pd.concat(training,ignore_index=True))
    csv(eval_,output,"proximity_crossfit_diagnostics.csv")
    csv(splits,output,"recording_splits.csv")
    del training
    levels, response_rows, interactions = [],[],[]
    print(f"Cross-fit complete. Scoring {len(tasks)} recordings.",flush=True)
    for k,(dataset,rec,e) in enumerate(tasks,1):
        path = output/"pair_frames"/stem(dataset,rec)
        f = score_frames(pd.read_parquet(path),dataset,rec,models)
        s,r,h = summarize_segments(e,f)
        parq(f,path)
        levels.append(s)
        response_rows.append(r)
        v = e.merge(h,on=["dataset","recording_id","interaction_id","event_type","ego_id",
                          "target_id","maneuver_id"],validate="one_to_one")
        v["pair_frame_file"] = f"pair_frames/{path.name}"
        v["trajectory_frame_file"] = f"trajectory_frames/{path.name}"
        interactions.append(v)
        print(f"[scoring {k}/{len(tasks)}] {dataset}/{rec}: {len(s)} rare-proximity segments, "
              f"{len(r)} deceleration candidates",flush=True)
        del f
    P=pd.concat(interactions,ignore_index=True)
    S=pd.concat(levels,ignore_index=True)
    R=pd.concat(response_rows,ignore_index=True)
    G=S[S.reference_10_frames & S.approach_and_ttc_below_4_2].copy() if len(S) else S
    for table in [P,S,R,G]:
        for column in list(table.columns):
            if column.endswith("_tick"):
                table[column.replace("_tick","_s")]=table[column]/OUTPUT_HZ
    if len(S):
        S["observed_span_s"]=(S.last_tight_tick-S.start_tick)/OUTPUT_HZ
        G["observed_span_s"]=(G.last_tight_tick-G.start_tick)/OUTPUT_HZ
    csv(P,output,"interaction_index.csv")
    csv(S,output,"rare_proximity_segments.csv")
    csv(G,output,"geometry_supported_candidates.csv")
    complete = complete_evolution_segments(G)
    csv(complete,output,"complete_evolution_candidates.csv")
    csv(R,output,"ordered_deceleration_candidates.csv")
    summary=summarize_counts(P,G,R,S)
    csv(summary,output,"sample_counts.csv")
    plot_cases(output,complete)
    manifest={
        "source_recordings":source_recordings,"recording_filter":list(recording_ids),
        "synchronization_hz":OUTPUT_HZ,"n_trajectory_frames":int(A.n_synchronized_vehicle_frames.sum()),
        "n_interactions":len(P),"n_pair_frames":int(P.n_synchronous_frames.sum()),
        "n_rare_proximity_segments":len(S),"n_geometry_supported_segments":len(G),
        "n_ordered_deceleration_candidates":len(R),
        "n_complete_evolution_candidates":len(complete),
        "parquet_format":"1.0, Snappy",
        "prox_model":"Recording-held-out continuously interpolated conditional lognormal CDF with training-side PIT calibration",
        "proximity":"center-to-center distance; conditioning features adapted from Jiao",
        "trajectory":"Position-observed constant-acceleration state model with white jerk, ML noise scales, RTS smoothing.",
        "lane_change_bounds":"Road-sign-adjusted offsets of 1/3 vehicle width from lane centers, contiguous paired observations",
        "reference_screen":{"n50_strictly_greater_than":REF_INTENSITY,"min_consecutive_sample_count":REF_N_FRAMES,
                            "TTC_strictly_less_than_s":REF_TTC,"intensity_equivalent_tail_p":REF_TAIL_P},
        "motion_recovery":"After same-pair intensity exits the reference band, two contiguous observations with nonpositive center closing and 2D TTC at or above the reference, before another tight segment.",
        "reference_sources":{
            "UnifiedConflictDetection":"https://github.com/Yiru-Jiao/UnifiedConflictDetection/tree/"+COMMIT_UNIFIED,
            "Reconstruct100CarNDSData":"https://github.com/Yiru-Jiao/Reconstruct100CarNDSData/tree/"+COMMIT_CAR100},
        "label_scope":"Trajectory-derived candidates. No verified crashes or near-crashes are assigned.",
    }
    (output/"run_manifest.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding="utf-8")
    print(summary.to_string(index=False),flush=True)
    print(f"Saved output to {output}",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--highd",type=Path)
    parser.add_argument("--ngsim",type=Path)
    parser.add_argument("--rescore",action="store_true",help="Refit scores from the synchronized archive at --output.")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--recording",action="append",default=[])
    args=parser.parse_args()
    if args.rescore:
        score_archive(args.output)
    else:
        if args.highd is None or args.ngsim is None:
            parser.error("--highd and --ngsim are required for a new extraction")
        run(args.highd,args.ngsim,args.output,args.recording)

