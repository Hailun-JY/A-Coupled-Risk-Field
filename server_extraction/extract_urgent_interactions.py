#!/usr/bin/env python3
"""Extract urgent following, lane-change and cut-in episodes from full recordings."""

import argparse
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import tempfile

import numpy as np
import pandas as pd

from interaction_geometry import CAUSAL_STATE, STATE, pair_geometry
from interaction_pairs import Roster, TrackIndex
from interaction_response import find_responses, runs
from trajectory_reconstruction import HZ, discover_recordings, reconstruct


@dataclass(frozen=True)
class Rules:
    horizon_s: float = 4.2
    trend_samples: int = 5
    confirm_frames: int = 3
    noise_multiplier: float = 1.96
    response_tail: float = .05
    ngsim_motion_scale_s: float = .30
    ttc_confirmation: str = "nominal"


SD = ["x_sd","y_sd","vx_sd","vy_sd"]
GEOMETRY_FIELDS = ["longitudinal_gap_m","lateral_gap_m","signed_body_margin_m","ttc_s",
                   "longitudinal_closing_mps","lateral_closing_mps","ttc_expanded_s","ttc_contracted_s"]
CASE_FIELDS = ["event_id","interaction_id","scene","ego_id","target_id","role","maneuver_id",
               "evidence","contraction_mode","first_loss_observed_tick","contraction_window_start_tick",
               "start_transition_observed","first_geometry_tick","first_response_tick","first_evidence_tick",
               "response_ids","response_actor_ids","min_observed_margin_tick","min_observed_margin_m",
               "min_positive_ttc_s","min_contracted_ttc_s","loss_longitudinal_max_m","loss_lateral_max_m",
               "recovery_tick","recovery_observed","last_evaluated_tick","duration_to_recovery_s"]


def contraction_metrics(geo,sd,ego,target,key,observable,settings):
    lag = settings.trend_samples
    step = np.arange(len(key))
    old = np.maximum(step-lag,0)
    available = (step>=lag) & (key[old]==key) & observable & observable[old]
    # Missing or suspect observations anywhere between endpoints invalidate the change.
    bad = np.r_[0,np.cumsum(~observable)]
    available &= (bad[step+1]-bad[old])==0
    losses = geo[old,:2]-geo[:,:2]
    uncertainty = settings.noise_multiplier*(sd[ego,:2]+sd[target,:2]+sd[ego[old],:2]+sd[target[old],:2])
    axial = available[:,None] & (losses>uncertainty) & (geo[:,4:6]>0)
    time_loss = available & (geo[:,7]>0) & (geo[:,7]<=settings.horizon_s)
    time_loss &= geo[old,6]>geo[:,7]+1/HZ
    return available,np.where(available[:,None],losses,np.nan),axial,time_loss


def frame_table(roster,index,smooth,sd,tracks,ego,target,active,settings):
    key = np.repeat(roster.interaction_id.to_numpy(np.int32),roster.n_frames)
    geo = pair_geometry(smooth,sd,ego,target,settings.noise_multiplier)
    ready = tracks.causal_ready.to_numpy() & ~tracks.outlying_position.to_numpy()
    observable = ready[ego] & ready[target]
    available,losses,axial,time_loss = contraction_metrics(geo,sd,ego,target,key,observable,settings)
    compression = axial.any(axis=1) | time_loss
    k = 3 if settings.ttc_confirmation=="nominal" else 7
    short_contact = (geo[:,3]>0) & (geo[:,k]>0) & (geo[:,k]<=settings.horizon_s)
    # At recovery all relevant space/time margins cease contracting and even
    # the expanded body envelopes no longer reach one another in the horizon.
    quiet = available & ~compression & (geo[:,6]>settings.horizon_s)
    return pd.DataFrame({
        "interaction_id":key,"tick":index.tick[ego],"active_phase":active,
        **{name:geo[:,i] for i,name in enumerate(GEOMETRY_FIELDS)},
        "observations_usable":observable,"contraction_observed":available,
        "longitudinal_margin_loss_m":losses[:,0],"lateral_margin_loss_m":losses[:,1],
        "longitudinal_contraction":axial[:,0],"lateral_contraction":axial[:,1],
        "time_margin_contraction":time_loss,"short_projected_contact":observable & short_contact,
        "geometry_evidence_frame":active & compression & short_contact,
        "quiet_evidence_frame":quiet,
    })


def sustained_starts(mask,n):
    return [a for a,b in runs(mask) if b-a>=n]


def case_label(r,tick,geo,mode,losses,valid_contraction,active,quiet_starts,first,last_cluster,
               end_limit,settings,serial,responses):
    a = first["start"]
    response = sorted({item for x in responses for item in x["responses"]})
    response_end = max((x[4]-tick[0]+1 for x in response),default=0)
    done_at = int(np.searchsorted(quiet_starts,max(last_cluster["end"],response_end),side="left"))
    recovery = quiet_starts[done_at] if done_at<len(quiet_starts) and quiet_starts[done_at]<end_limit else None
    last = int(recovery) if recovery is not None else end_limit-1
    geometry = [x["geometry"] for x in responses if x["geometry"] is not None]
    g = int(tick[min(geometry)]) if geometry else np.nan
    b = int(response[0][0]) if response else np.nan
    best = a+int(np.argmin(geo[a:last+1,2]))
    ttc = geo[a:last+1,3]
    ttc = ttc[ttc>0]
    ttc_robust = geo[a:last+1,7]
    ttc_robust = ttc_robust[ttc_robust>0]
    sustained = np.vstack([mode[x["start"]:x["end"]] for x in responses]).any(axis=0)
    channels = "+".join(k for flag,k in zip(sustained,("longitudinal","lateral","time")) if flag)
    return (serial,r.interaction_id,r.scene,r.ego_id,r.target_id,r.role,r.maneuver_id,
            "geometry_and_response" if geometry and response else "geometry" if geometry else "response",
            channels,int(tick[a]),int(tick[a-settings.trend_samples]),
            bool(a>0 and active[a-1] and valid_contraction[a-1] and not mode[a-1].any()),
            g,b,int(np.nanmin([g,b])), ";".join(str(x[1]) for x in response),
            ";".join(str(x) for x in sorted({x[2] for x in response})),
            int(tick[best]),float(geo[best,2]),float(np.min(ttc)) if len(ttc) else np.nan,
            float(np.min(ttc_robust)) if len(ttc_robust) else np.nan,
            float(np.nanmax(losses[a:last+1,0])),float(np.nanmax(losses[a:last+1,1])),
            int(tick[recovery]) if recovery is not None else np.nan,recovery is not None,
            int(tick[last]),float((tick[recovery]-tick[a])/HZ) if recovery is not None else np.nan)


def summarize_pairs(roster,frames,ego,target,detected_responses,settings):
    events,overview = [],[]
    tick = frames.tick.to_numpy()
    geo = frames[GEOMETRY_FIELDS].to_numpy()
    mode = frames[["longitudinal_contraction","lateral_contraction","time_margin_contraction"]].to_numpy()
    losses = frames[["longitudinal_margin_loss_m","lateral_margin_loss_m"]].to_numpy()
    active = frames.active_phase.to_numpy()
    observable = frames.contraction_observed.to_numpy()
    geom = frames.geometry_evidence_frame.to_numpy()
    quiet = frames.quiet_evidence_frame.to_numpy()
    nominal = frames.short_projected_contact.to_numpy()
    offsets = np.r_[0,np.cumsum(roster.n_frames.to_numpy())]
    for off,end,r in zip(offsets[:-1],offsets[1:],roster.itertuples()):
        measure = observable[off:end]
        activity = active[off:end]
        angular = mode[off:end]
        compress = activity & angular.any(axis=1)
        supported = []
        for a,b in runs(compress):
            if b-a < settings.confirm_frames:
                continue
            g = sustained_starts(geom[off+a:off+b],settings.confirm_frames)
            response = []
            if detected_responses:
                for i in range(off+a,off+b):
                    response.extend(detected_responses.get((ego[i],r.target_id),()))
                    response.extend(detected_responses.get((target[i],r.ego_id),()))
                response = [r for r in response if r[4]<=tick[end-1]]
            if g or response:
                supported.append({
                    "start":a,"end":b,"geometry":a+g[0] if g else None,
                    "responses":response,
                })
        quiet_starts = np.asarray(sustained_starts(quiet[off:end],settings.confirm_frames),dtype=np.int32)
        # Adjacent evidence bursts without an observed recovery form one episode.
        clusters = []
        for part in supported:
            if clusters:
                last = clusters[-1][-1]["end"]
                response_end = max((r[4]-tick[off]+1 for x in clusters[-1] for r in x["responses"]),default=0)
                last = max(last,response_end)
                appeared = np.searchsorted(quiet_starts,part["start"])>np.searchsorted(quiet_starts,last)
                if not appeared:
                    clusters[-1].append(part)
                    continue
            clusters.append([part])
        for i,c in enumerate(clusters):
            limit = clusters[i+1][0]["start"] if i+1<len(clusters) else end-off
            events.append(case_label(r,tick[off:end],geo[off:end],angular,losses[off:end],
                                     measure,activity,quiet_starts,c[0],c[-1],limit,
                                     settings,len(events)+1,c))
        visible = np.flatnonzero(activity & measure)
        good = len(visible)
        status = "observation_insufficient"
        if clusters:
            status = "urgent_candidate"
        elif good>=settings.confirm_frames:
            status = "observed_without_qualifying_evidence"
            if (visible[-1]-visible[0]+1==good and not compress.any()
                    and quiet[off:end][visible].all() and r.lateral_phase_status!="phase_censored"
                    and visible[-1]==np.flatnonzero(activity)[-1]):
                status = "stable_control_candidate"
        t0,t1 = (int(tick[off+visible[0]]),int(tick[off+visible[-1]])) if good else (np.nan,np.nan)
        overview.append((good,t0,t1,int(compress.sum()),int((activity & nominal[off:end]).sum()),len(clusters),status))
    fields = ["n_usable_change_frames","first_usable_change_tick","last_usable_change_tick",
              "n_shortening_frames","n_short_contact_frames","n_urgent_segments","status"]
    return pd.concat([roster,pd.DataFrame(overview,columns=fields)],axis=1),pd.DataFrame(events,columns=CASE_FIELDS)


TABLES = ["interaction_index","urgent_events","maneuvers","lane_centres","response_audit","response_calibration",
          "reconstruction_audit"]
VERSION = "1.0"


def ordered_table(frame,recording):
    return frame.assign(dataset=recording.dataset,recording=recording.name,site=recording.site)


def write_csv(frame,path):
    stage = path.with_suffix(".csv.tmp")
    frame.to_csv(stage,index=False,encoding="utf-8-sig")
    os.replace(stage,path)


def write_json(data,path):
    stage = path.with_suffix(".json.tmp")
    stage.write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+"\n",encoding="utf-8")
    os.replace(stage,path)


def add_seconds(frame):
    for name in list(frame.columns):
        if name.endswith("_tick"):
            frame[name[:-5]+"_s"] = frame[name]/HZ
    return frame


def process_recording(recording,settings,output,skip_pair_frames):
    stage = Path(tempfile.mkdtemp(prefix=f".{recording.name}-partial-",dir=output.parent))
    tracks,lanes,audit = reconstruct(recording,settings.ngsim_motion_scale_s)
    if audit["possible_csv_row_cap"]:
        print("  NGSIM CSV has exactly 1,048,575 data rows. Check coverage against the official TXT.",flush=True)
    index = TrackIndex(tracks)
    roster_builder = Roster(index,lanes)
    roster,moves,ego,target,active = roster_builder.extract()
    smooth = np.ascontiguousarray(tracks[STATE].to_numpy(np.float32))
    online = np.ascontiguousarray(tracks[CAUSAL_STATE].to_numpy(np.float32))
    deviations = np.ascontiguousarray(tracks[SD].to_numpy(np.float32))
    responses,calibration,detected = find_responses(tracks,index,roster_builder.lateral,online,smooth,deviations,settings)
    frames = frame_table(roster,index,smooth,deviations,tracks,ego,target,active,settings)
    pairs,events = summarize_pairs(roster,frames,ego,target,detected,settings)
    prefix = f"recordings/{recording.dataset}/{recording.name}"
    pairs["trajectory_file"] = prefix+"/trajectory_frames.parquet"
    pairs["pair_file"] = "" if skip_pair_frames else prefix+"/pair_frames.parquet"
    pairs = add_seconds(pairs)
    events = add_seconds(events)
    responses = add_seconds(responses)
    data = [pairs,events,add_seconds(moves),lanes,responses,calibration,
            pd.DataFrame([{**audit,"source_file":str(recording.path),"source_format":recording.source}])]
    for name,table in zip(TABLES,data):
        write_csv(ordered_table(table,recording),stage/(name+".csv"))
    tracks.to_parquet(stage/"trajectory_frames.parquet",index=False,compression="snappy",version="1.0")
    if not skip_pair_frames:
        frames.to_parquet(stage/"pair_frames.parquet",index=False,compression="snappy",version="1.0")
    os.rename(stage,output)
    return len(pairs),len(events)


def gather_recordings(output,recordings):
    result = {}
    for name in TABLES:
        tables = [pd.read_csv(output/"recordings"/r.dataset/r.name/(name+".csv"),
                              dtype={"recording":str},low_memory=False) for r in recordings]
        populated = [t for t in tables if not t.empty]
        table = pd.concat(populated,ignore_index=True) if populated else tables[0].iloc[0:0]
        result[name] = table
        write_csv(table,output/(name+".csv"))
    e = result["urgent_events"]
    p = result["interaction_index"]
    counts = p.groupby(["dataset","scene"]).status.value_counts().unstack(fill_value=0)
    if len(e):
        details = e.groupby(["dataset","scene"]).evidence.value_counts().unstack(fill_value=0)
        counts = counts.join(details,how="outer").fillna(0).astype(int)
        complete = e[e.start_transition_observed & e.recovery_observed]
    else:
        complete = e
    write_csv(counts.reset_index(),output/"sample_counts.csv")
    write_csv(complete,output/"complete_evolution_candidates.csv")
    return {"completed_recordings":len(recordings),"synchronous_pairs":len(p),
            "urgent_segments":len(e),"complete_evolution_candidates":len(complete),
            "ngsim_files_at_possible_csv_row_cap":int(result["reconstruction_audit"].possible_csv_row_cap.sum())}


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data-root",type=Path,default=Path("/data/datasets/trajdata"))
    p.add_argument("--highd",type=Path,help="Folder containing official HighD recordings.")
    p.add_argument("--ngsim",type=Path,help="Folder containing NGSIM I-80 and US-101 recordings.")
    p.add_argument("--standardized",type=Path,help="Previous standardized_tracks folder, with highd/ and ngsim/.")
    p.add_argument("--source",choices=["auto","native","standardized"],default="auto")
    p.add_argument("--dataset",action="append",choices=["highd","ngsim"])
    p.add_argument("--recording",action="append",help="Limit a quality check to one or more recording names.")
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--geometry-horizon-s",type=float,default=4.2)
    p.add_argument("--trend-s",type=float,default=.5)
    p.add_argument("--confirm-frames",type=int,default=3)
    p.add_argument("--noise-multiplier",type=float,default=1.96)
    p.add_argument("--response-tail",type=float,default=.05)
    p.add_argument("--ngsim-min-motion-scale-s",type=float,default=.30)
    p.add_argument("--ttc-confirmation",choices=["nominal","contracted"],default="nominal")
    p.add_argument("--skip-pair-frames",action="store_true",help="Keep trajectories and indices without saving pair Parquet.")
    p.add_argument("--dry-run",action="store_true")
    p.add_argument("--resume",action="store_true",help="Reuse finished partitions from the same inputs and settings.")
    return p.parse_args()


def main():
    cli = arguments()
    numeric = [cli.geometry_horizon_s,cli.trend_s,cli.noise_multiplier,cli.response_tail,cli.ngsim_min_motion_scale_s]
    if not all(math.isfinite(x) and x>0 for x in numeric):
        raise SystemExit("Numeric settings must be positive and finite.")
    if (cli.geometry_horizon_s<=cli.trend_s or cli.trend_s<2/HZ or cli.confirm_frames<2
            or cli.response_tail>=.5 or cli.ngsim_min_motion_scale_s<.20
            or cli.ngsim_min_motion_scale_s>1.):
        raise SystemExit("Use horizon > trend >= 0.20 s, confirm-frames >=2, response-tail <.5, and NGSIM scale 0.20–1.00 s.")
    settings = Rules(cli.geometry_horizon_s,int(round(cli.trend_s*HZ)),cli.confirm_frames,cli.noise_multiplier,
                     cli.response_tail,cli.ngsim_min_motion_scale_s,cli.ttc_confirmation)
    root = cli.data_root/"ndd_pipeline"
    recordings = discover_recordings(cli.highd or root/"HighD",cli.ngsim or root/"NGSIM",
                                     cli.standardized or root/"processed"/"standardized_tracks",cli.source)
    wanted = set(cli.dataset or ["highd","ngsim"])
    recordings = [r for r in recordings if r.dataset in wanted]
    if cli.recording:
        available = {r.name for r in recordings}
        if set(cli.recording)-available:
            raise SystemExit(f"Unknown recordings: {', '.join(sorted(set(cli.recording)-available))}")
        recordings = [r for r in recordings if r.name in cli.recording]
    elif wanted-{r.dataset for r in recordings}:
        raise SystemExit("One or more datasets are missing. Use --highd, --ngsim or --standardized, or select --dataset.")
    if not recordings:
        raise SystemExit("No recordings selected.")
    if cli.dry_run:
        for r in recordings:
            print(r.dataset,r.name,r.source,r.path)
        print(f"{len(recordings)} recordings")
        return
    inputs = []
    for r in recordings:
        paths = [r.path]
        if r.source=="native" and r.dataset=="highd":
            paths.extend(r.path.with_name(r.name+s) for s in ("_recordingMeta.csv","_tracksMeta.csv"))
        files = [{"path":str(x.resolve()),"bytes":x.stat().st_size,"mtime_ns":x.stat().st_mtime_ns} for x in paths]
        inputs.append({**asdict(r),"path":str(r.path),"source_files":files})
    code_files = ["extract_urgent_interactions.py","trajectory_reconstruction.py","interaction_pairs.py",
                  "interaction_geometry.py","interaction_response.py"]
    source_dir = Path(__file__).resolve().parent
    fingerprints = {name:sha256((source_dir/name).read_bytes()).hexdigest() for name in code_files}
    spec = {"version":VERSION,"source_hashes":fingerprints,"settings":asdict(settings),"synchronization_hz":HZ,
            "skip_pair_frames":cli.skip_pair_frames,"recordings":inputs}
    output = cli.output
    manifest = output/"run_config.json"
    if cli.resume:
        if not manifest.is_file() or json.loads(manifest.read_text(encoding="utf-8"))!=spec:
            raise SystemExit("Resume requires the same input files, settings and program version.")
    else:
        output.mkdir(parents=True,exist_ok=False)
        write_json(spec,manifest)
    for k,r in enumerate(recordings,1):
        target = output/"recordings"/r.dataset/r.name
        if target.is_dir():
            print(f"[{k}/{len(recordings)}] {r.dataset}/{r.name} already complete",flush=True)
            continue
        target.parent.mkdir(parents=True,exist_ok=True)
        print(f"[{k}/{len(recordings)}] {r.dataset}/{r.name} ({r.source})",flush=True)
        pairs,events = process_recording(r,settings,target,cli.skip_pair_frames)
        print(f"  {pairs} synchronized pair intervals, {events} urgent candidates",flush=True)
    totals = gather_recordings(output,recordings)
    write_json(totals,output/"run_summary.json")
    print(f"{totals} -> {output}",flush=True)


if __name__=="__main__":
    main()
