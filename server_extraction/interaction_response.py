"""Detect new motion changes and audit the observed targets they could address."""

import numpy as np
import pandas as pd

from interaction_geometry import reach_and_response
from trajectory_reconstruction import HZ


RESPONSE_FIELDS = ["response_id","actor_id","onset_tick","last_pre_response_tick","confirmation_tick",
                   "motion_change","axis_velocity_change_mps","delta_velocity_uncertainty_mps",
                   "background_level_cutoff_mps2","background_change_cutoff_mps2","status",
                   "n_compatible_targets","compatible_target_ids","attributed_target_id",
                   "closest_time_no_response_s","min_margin_no_response_m","action_margin_gain_m"]


def runs(mask):
    switches = np.flatnonzero(np.diff(np.r_[False,mask,False]))
    return zip(switches[::2],switches[1::2])


def fit_response_cutoffs(tracks,index,changing,lag,tail):
    # Numeric levels come from ordinary motion in this recording at four
    # speed ranges. A sampling stride limits density from repeated frames.
    idx = np.arange(len(tracks))
    old = np.maximum(idx-lag,0)
    history = (index.native_segment[old]==index.native_segment) & (index.tick-index.tick[old]==lag)
    history &= tracks.causal_ready.to_numpy() & tracks.causal_ready.to_numpy()[old]
    clean = ~tracks.outlying_position.to_numpy()
    history &= clean & clean[old]
    along = tracks.ax.to_numpy()*index.direction
    across = tracks.ay.to_numpy()
    longitudinal = -along
    longitudinal_change = along[old]-along
    lateral = np.abs(across)
    lateral_change = np.abs(across-across[old])
    signals = np.column_stack([longitudinal,longitudinal_change,lateral,lateral_change])
    speed = np.abs(tracks.vx.to_numpy())
    reference = history & ~changing & ~changing[old] & (index.lane>0) & (index.lane==index.lane[old])
    reference &= index.tick%HZ==0
    if reference.sum()<200:
        return history,old,signals,None,pd.DataFrame()
    edges = np.unique(np.quantile(speed[reference],[.25,.5,.75]))
    groups = np.searchsorted(edges,speed,side="right")
    thresholds = np.empty((len(edges)+1,4))
    audit = []
    for group in range(len(thresholds)):
        m = reference & (groups==group)
        support = int(m.sum())
        estimate = m if support>=100 else reference
        thresholds[group] = np.maximum(np.quantile(signals[estimate],1-tail,axis=0),0)
        lo = edges[group-1] if group else np.nan
        hi = edges[group] if group<len(edges) else np.nan
        audit.append((group,lo,hi,support,int(estimate.sum()),*thresholds[group]))
    names = ["speed_group","speed_lower_mps","speed_upper_mps","group_frames","fit_frames",
             "brake_level_mps2","brake_change_mps2","lateral_level_mps2","lateral_change_mps2"]
    return history,old,signals,thresholds[groups],pd.DataFrame(audit,columns=names)


def find_responses(tracks,index,changing,online,smooth,sd,settings):
    history,old,signals,cuts,calibration = fit_response_cutoffs(
        tracks,index,changing,settings.trend_samples,settings.response_tail)
    if cuts is None:
        return pd.DataFrame(columns=RESPONSE_FIELDS),calibration,{}
    ay = tracks.ay.to_numpy()
    act_sd = tracks[["ax_sd","ay_sd"]].to_numpy()
    noisy = tracks.outlying_position.to_numpy()
    ready = tracks.causal_ready.to_numpy()
    axis_name = ("new_deceleration","lateral_avoidance_candidate")
    response_rows, detected = [],{}
    for axis in (0,1):
        level,change = signals[:,2*axis],signals[:,2*axis+1]
        z = settings.noise_multiplier
        new_motion = (history & (level>np.maximum(cuts[:,2*axis],z*act_sd[:,axis]))
                      & (change>np.maximum(cuts[:,2*axis+1],z*(act_sd[:,axis]+act_sd[old,axis]))))
        if axis==1:
            # The acceleration must build in the direction of the lateral change.
            new_motion &= ay*(ay-ay[old])>0
        for lo,hi in zip(index.bounds[:-1],index.bounds[1:]):
            if hi-lo<=settings.confirm_frames or not new_motion[lo:hi].any():
                continue
            direction_masks = (new_motion[lo:hi],) if axis==0 else (
                new_motion[lo:hi] & (ay[lo:hi]>0),new_motion[lo:hi] & (ay[lo:hi]<0))
            for mask in direction_masks:
                for start,end in runs(mask):
                    if end-start < settings.confirm_frames or start==0:
                        continue
                    onset,pre,final = lo+start,lo+start-1,lo+min(end-1,start+settings.trend_samples)
                    if not history[pre] or noisy[pre:final+1].any():
                        continue
                    change_v = smooth[final,2+axis]-online[pre,2+axis]
                    velocity_error = z*(sd[pre,2+axis]+sd[final,2+axis])
                    if abs(change_v)<=velocity_error:
                        continue
                    if axis==0 and index.direction[pre]*change_v>=0:
                        continue
                    if axis==1 and change_v*ay[onset]<=0:
                        continue
                    rows = index.snapshot(index.tick[pre])
                    vehicle = int(index.id[pre])
                    is_other = (index.id[rows]!=vehicle) & (index.direction[rows]==index.direction[pre])
                    is_other &= ready[rows] & ~noisy[rows]
                    rows = rows[is_other]
                    elapsed = (index.tick[final]-index.tick[pre])/HZ
                    outcome = reach_and_response(online,smooth,sd,index.direction,pre,final,rows,
                                                 settings.horizon_s,elapsed,z,axis)
                    matched = np.flatnonzero(np.isfinite(outcome[:,0]))
                    target = when = margin = gain = np.nan
                    status = "no_supported_target"
                    if len(matched)>1:
                        status = "multiple_plausible_targets"
                    if len(matched)==1:
                        chosen = matched[0]
                        target = int(index.id[rows[chosen]])
                        when,margin,gain = outcome[chosen]
                        # Keep radar-style identity and observation checks in
                        # roadside data as well. A disappearing target does not
                        # provide observed evidence for this response.
                        same_target = index.at(target,index.tick[pre:final+1])
                        complete = (same_target>=0).all()
                        if complete:
                            complete = (not noisy[same_target].any()
                                        and index.native_segment[same_target[0]]==index.native_segment[same_target[-1]])
                        status = "unique_plausible_target" if complete else "target_followup_unavailable"
                    response_id = len(response_rows)+1
                    response_rows.append((
                        response_id,vehicle,int(index.tick[onset]),int(index.tick[pre]),int(index.tick[final]),
                        axis_name[axis],float(change_v),float(velocity_error),float(cuts[onset,2*axis]),
                        float(cuts[onset,2*axis+1]),status,len(matched),
                        ";".join(map(str,index.id[rows[matched]])),target,when,margin,gain))
                    if status=="unique_plausible_target":
                        detected.setdefault((pre,target),[]).append(
                            (int(index.tick[onset]),response_id,vehicle,axis_name[axis],int(index.tick[final])))
    return pd.DataFrame(response_rows,columns=RESPONSE_FIELDS),calibration,detected
