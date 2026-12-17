#!/usr/bin/env python3
"""Export reconstructed, video-labelled 100-Car events for external inspection."""

import argparse
from collections import Counter
import json
from pathlib import Path
from shutil import copy2
import subprocess
import sys

import numpy as np
import pandas as pd

from interaction_geometry import pair_geometry


SOURCES = ["preprocessing_100Car.py","processing_100Car.py","event_matching.py","utils_ekf.py","utils_data.py"]
RAW = ["100CarVehicleInformation.csv","100CarEventVideoReducedData.csv",
       "HundredCar_Crash_Public_Compiled.txt","HundredCar_NearCrash_Public_Compiled.txt"]
MOTOR_VEHICLES = ("automobile","pickup truck","sport utility vehicle","van","large truck","tractor trailer",
                  "heavy truck","minivan","bus","truck","light truck","motorcycle","single-unit straight truck")


def reconstruct_reference(repo,work):
    for name in ("RawData","CleanedData","ProcessedData","MatchedEvents"):
        (work/name).mkdir(parents=True,exist_ok=False)
    for name in RAW:
        copy2(repo/"RawData"/name,work/"RawData"/name)
    for name in SOURCES:
        copy2(repo/name,work/name)
    matching = work/"event_matching.py"
    contents = matching.read_text(encoding="utf-8")
    # Equivalent quote spelling for Python 3.10/3.11. Only in the scratch copy.
    old = "print(f'There are {data_ego['trip_id'].nunique()} trips processed')"
    new = 'print(f"There are {data_ego[\'trip_id\'].nunique()} trips processed")'
    if old in contents:
        matching.write_text(contents.replace(old,new),encoding="utf-8")
    runner = ("import matplotlib; matplotlib.use('Agg'); import matplotlib.figure,runpy; "
              "matplotlib.figure.Figure.savefig=lambda *a, **k: None; "
              "runpy.run_path('processing_100Car.py',run_name='__main__')")
    with (work/"reconstruction.log").open("w",encoding="utf-8") as log:
        for args in (["preprocessing_100Car.py"],["-c",runner],["event_matching.py"]):
            print("100-Car",args[0],flush=True)
            subprocess.run([sys.executable,"-u",*args],cwd=work,stdout=log,stderr=subprocess.STDOUT,check=True)
    return work/"MatchedEvents"


def prepare_frames(dataset):
    parts = []
    for suffix in ("i","j"):
        x,y,heading,speed,length,width = (dataset[f"{k}_{suffix}"].to_numpy(float)
                                         for k in ("x","y","psi","speed","length","width"))
        parts.append(np.column_stack([x,y,speed*np.cos(heading),speed*np.sin(heading),heading,length,width]))
    n = len(dataset)
    both = np.ascontiguousarray(np.vstack(parts))
    zeros = np.zeros((len(both),4))
    return pair_geometry(both,zeros,np.arange(n),np.arange(n)+n,0)


def inspect(matched,output,horizon):
    all_cases,all_frames,counts = [],[],Counter()
    for severity,filename in (("crash","Crashes"),("near_crash","NearCrashes")):
        table = pd.read_hdf(matched/f"HundredCar_{filename}.h5",key="data")
        meta = pd.read_csv(matched/f"HundredCar_metadata_{filename}.csv").set_index("webfileid")
        counts[f"repository_matched_{severity}"] = int(table.trip_id.nunique())
        for trip,z in table.groupby("trip_id",sort=True):
            if trip not in meta.index:
                continue
            m = meta.loc[trip]
            if not str(m["target type"]).strip().lower().startswith(MOTOR_VEHICLES):
                counts[f"excluded_unverified_motor_vehicle_{severity}"] += 1
                continue
            z = z.sort_values("time").copy()
            if z.time.duplicated().any() or z.target_id.nunique()!=1:
                counts[f"excluded_ambiguous_pair_{severity}"] += 1
                continue
            time = z.time.to_numpy(float)
            observed = z.event.astype(bool).to_numpy()
            if not observed.any():
                counts[f"excluded_unobserved_video_window_{severity}"] += 1
                continue
            numeric = ["x_i","y_i","psi_i","speed_i","width_i","length_i",
                       "x_j","y_j","psi_j","speed_j","width_j","length_j"]
            if not np.isfinite(z[numeric].to_numpy(float)).all():
                counts[f"excluded_incomplete_states_{severity}"] += 1
                continue
            g = prepare_frames(z)
            z["severity"] = severity
            z["time_from_video_start_s"] = time-time[observed][0]
            z["signed_body_margin_m"] = g[:,2]
            z["nominal_ttc_s"] = g[:,3]
            short = (g[:,3]>0)&(g[:,3]<=horizon)
            all_frames.append(z)
            counts[f"external_motor_vehicle_{severity}"] += 1
            counts[f"external_short_ttc_in_video_{severity}"] += int(np.any(short & observed))
            all_cases.append((trip,severity,int(z.target_id.iloc[0]),m["target type"],m["target"],
                              time[observed][0],time[observed][-1],int(observed.sum()),
                              float(np.min(g[observed,2])),bool(np.any(short & observed)),
                              bool(np.any(np.diff(time)>.15))))
    fields = ["trip_id","official_severity","radar_target_id","target_type","target_description",
              "observed_video_start_s","observed_video_end_s","n_video_event_frames",
              "min_signed_body_margin_in_video_m","short_nominal_ttc_in_video","time_gaps_present"]
    pd.DataFrame(all_cases,columns=fields).to_csv(output/"100car_reference_events.csv",index=False,encoding="utf-8-sig")
    if all_frames:
        pd.concat(all_frames,ignore_index=True).to_parquet(output/"100car_reference_pair_frames.parquet",
                                                         index=False,compression="snappy",version="1.0")
    details = {"nominal_ttc_reference_s":horizon,"counts":dict(counts),
               "scope":"Video-event reference with repository radar target matching, selected crash/near-crash only."}
    (output/"100car_reference_summary.json").write_text(json.dumps(details,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(details,indent=2),flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--repository",type=Path,help="Reconstruct100CarNDSData with RawData.")
    source.add_argument("--matched",type=Path,help="MatchedEvents already produced by the repository.")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--horizon-s",type=float,default=4.2)
    cli = parser.parse_args()
    if not np.isfinite(cli.horizon_s) or cli.horizon_s<=0:
        parser.error("--horizon-s must be positive and finite.")
    cli.output.mkdir(parents=True,exist_ok=False)
    matched = cli.matched
    if cli.repository:
        matched = cli.repository/"MatchedEvents"
        required = [f"HundredCar_{prefix}{name}.{suffix}" for name in ("Crashes","NearCrashes")
                    for prefix,suffix in (("","h5"),("metadata_","csv"))]
        if not all((matched/name).is_file() for name in required):
            matched = reconstruct_reference(cli.repository,cli.output/"100car_reconstruction")
    inspect(matched,cli.output,cli.horizon_s)


if __name__=="__main__":
    main()
