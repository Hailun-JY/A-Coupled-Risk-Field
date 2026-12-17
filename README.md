# A Coupled Risk Field (CRF)

**Identifying Safety-Critical Vehicle Interactions and Characterizing Risk Evolution**

Research code, selected real-world interaction samples, visualization tools, and archived evaluation results accompanying the manuscript:

> **A Coupled Risk Field for Identifying Safety-Critical Vehicle Interactions and Characterizing Risk Evolution**  
> Hailun Zhang, Hao Cheng, Jianqiang Wang, Lu Yang, Ke Liu, Rui Fu, and Xiangmo Zhao

[中文使用说明](README_使用说明.md) · [Server extraction guide / 服务器提取说明](server_extraction/README_服务器使用.md)

## Overview

Vehicle interactions can become urgent through longitudinal closing, lateral encroachment, or their combination. Similar initial gaps and relative speeds can develop into substantially different interaction processes.

The **coupled risk field (CRF)** represents these processes using vehicle geometry and relative motion. It supports identification of safety-critical interactions and interpretation of how risk **forms, escalates, and subsides**. Three complementary primitives are evaluated under a shared short-horizon prediction geometry:

| Primitive | Physical interpretation |
| --- | --- |
| **Vehicle occupancy, O** | Spatial proximity associated with vehicle position, dimensions, and orientation. |
| **Relative closing, C** | The approach trend between vehicles, conditioned on their relative spatial configuration. |
| **Predicted body clearance, B** | Boundary proximity between oriented vehicle bodies at a common prediction time. |

The repository considers **car-following (CF)**, **ego lane changing (LC)**, and **front-vehicle cut-in (CI)** interactions. The CI viewpoint treats the affected target-lane follower as the ego vehicle.

![Spatial risk-field evolution for US-101 car-following, lane-change, and cut-in examples](outputs/real_fields/Overview_US101_20261215_095904_254.png)

*Examples of spatial risk-field evolution. Prediction horizons are extrapolations from the current observed states; they are distinct from the actual observation-time axis.*

## Repository contents and release status

| Path | Contents |
| --- | --- |
| `real_demo/` | Spatial-field visualization code, three US-101 case files, case indices, and frozen parameters. |
| `server_extraction/` | Python tools for trajectory reconstruction, interaction extraction, response attribution, and 100-Car reference preparation. |
| `original_validation/` | Archived MATLAB/Python implementations and the original matched-sample validation workflow. |
| `reference_results/` | Archived recognition metrics and trajectory-level summaries from the larger evaluation. |
| `outputs/` | Saved scores, figures, MATLAB results, and an archived package-test report. |
| `tests/` | Regression and input-interface checks. |
| `run_urgent_*.m`, `ui_*.m` | MATLAB entry points for scoring, CSV import, and interactive visualization. |

**Current public snapshot:** the root-level MATLAB entry points expect a packaged `core/` directory and a `data/` directory containing the standardized demonstration tables. These directories are not present in the current repository snapshot. Add the corresponding package files before running the MATLAB commands below. Archived kernel routines in `original_validation/` do not, by themselves, satisfy the current startup path checks. The Chinese guide also refers to a `docs/` directory that is not currently tracked.

The committed `real_demo/source_data/` files and saved figures can already be inspected. Full source datasets and the complete matched-trajectory archive are external to this repository.

## Model and frozen configuration

At observation time $t$, both vehicles are extrapolated using constant velocity and fixed heading. The three primitives are evaluated at the predicted ego center at the **same** prediction horizon $\tau$. The frozen configuration computes

$$
S(t)=\max_{\tau\in\{0,0.1,\ldots,3.4\}}
\left[1-\exp\left(-2O(t,\tau)-4.5C(t,\tau)-2.5B(t,\tau)\right)\right].
$$

All primitive values in this expression use the same pair geometry. Their separate maxima are not combined. Coupling is implemented through shared geometry, motion-dependent responses, and evaluation along a common predicted path.

| Setting | Frozen value |
| --- | --- |
| Maximum prediction horizon | 3.4 s |
| Prediction step | 0.1 s |
| Occupancy / closing / clearance weights | 2.0 / 4.5 / 2.5 |
| Closing-response center | 0.5 m/s |
| Lateral buffer | 0.9 m |
| Closing range | 30 m |
| Clearance reference / cutoff / scale | 3 / 14 / 1.4 m |
| Alarm threshold | 0.730756018007827 |

See [`ui_config.m`](ui_config.m) and [`frozen_parameters.csv`](real_demo/source_data/frozen_parameters.csv). The configuration was selected on NGSIM I-80 and is kept fixed for the demonstration and transferred evaluations. Names containing `v13` identify the implementation version; **CRF** is the model name used in the manuscript.

The score is a bounded risk indicator, **not a calibrated collision probability**. It describes the consequences of continued current motion and does not independently infer driver intention or select an avoidance maneuver.

## Environment

- **MATLAB R2022b**: the research and visualization environment.
- **Python 3.12**: the reported research environment; the extraction guide supports Python 3.10 or later, subject to dependency compatibility.
- Python dependencies are specified in [`server_extraction/requirements.txt`](server_extraction/requirements.txt). Additional 100-Car preparation dependencies are in [`requirements-100car.txt`](server_extraction/requirements-100car.txt).

## MATLAB workflow

Clone the repository and open its root folder in MATLAB:

```bash
git clone https://github.com/Hailun-JY/A-Coupled-Risk-Field.git
cd A-Coupled-Risk-Field
```

**After supplying the missing `core/` and `data/` package directories**, run:

```matlab
startup_urgent_project;
[F, S] = run_urgent_demo;

% Interactive vehicle-pair views
ui_player('US101_CF_urgent');
ui_player('US101_LC_urgent');
ui_player('US101_CI_urgent');

% Spatial field and primitive decomposition
run_urgent_real_fields('overview');
run_urgent_real_fields('player', 'US101_LC');
```

`F` contains framewise scores and geometry; `S` summarizes each segment. The intended standardized demo contains three critical segments and their ordinary controls. The packaged tables are `data/demo_tracks.csv` and `data/demo_pairs.csv`.

The committed source cases are [`US101_CF.csv`](real_demo/source_data/US101_CF.csv), [`US101_LC.csv`](real_demo/source_data/US101_LC.csv), and [`US101_CI.csv`](real_demo/source_data/US101_CI.csv). They contain reconstructed vehicle states, existing labels, and archived scores. They use the case-cache schema and are **not** direct substitutes for the standardized track and pair tables.

Scores and figures are written to `outputs/demo/` and `outputs/real_fields/`. PNG files provide previews; PDF and FIG files support figure inspection and editing.

## Scoring your own data

Prepare two CSV tables with explicit SI units and body-center coordinates. [`ui_load_data.m`](ui_load_data.m) validates the required columns.

| Table | Required columns |
| --- | --- |
| Vehicle states | `recording_id`, `track_id`, `time_s`, `x_m`, `y_m`, `vx_mps`, `vy_mps`, `heading_rad`, `length_m`, `width_m`, `ready` |
| Pair index | `pair_id`, `recording_id`, `ego_id`, `target_id`, `start_s`, `end_s`, `reference_s`, `label`, `label_source` |

Use seconds, meters, m/s, and radians. Positions refer to vehicle-body centers. Labels are `1` for critical, `0` for ordinary, and `NaN` when unknown. Include `scene` and `role` metadata for scenario interpretation and visualization.

With the MATLAB dependencies in place:

```matlab
[F, S] = run_urgent_on_csv( ...
    'my_tracks.csv', 'my_pairs.csv', 'my_results', 'exclude_reverse');

[T, I] = ui_load_data('my_tracks.csv', 'my_pairs.csv');
ui_player('your_pair_id', T, I);
```

The interface synchronizes observations shared by the two vehicles without interpolation across missing frames. It scores supplied states; it does not automatically reconstruct raw trajectories, assign event labels, or recalibrate the model. [`ui_import_csv.m`](ui_import_csv.m) supports explicit coordinate, unit, heading, and position-reference mappings.

Quality handling is configurable:

- `flag`: retain archived states and mark velocity estimates opposing vehicle heading.
- `exclude_reverse`: leave affected frame scores and alarms as `NaN`.

Reverse-motion flags use velocity projected onto vehicle heading, so ordinary travel in an oppositely directed lane is not rejected solely because world-coordinate velocity is negative.

## Extracting interactions from source recordings

The Python extraction workflow operates separately from the MATLAB demonstration. It identifies candidate vehicle pairs, reconstructs trajectories, checks sustained margin contraction, and records either geometric conflict evidence or an attributable evasive-response candidate. **CRF scores are not used to assign extraction labels.**

```bash
cd server_extraction
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python extract_urgent_interactions.py --help
```

Replace the example paths below with local dataset and output locations. Run a discovery check first:

```bash
DATA_ROOT=/path/to/trajdata \
OUTPUT_ROOT=/path/to/output/urgent_interactions \
bash run_urgent_interactions.sh \
  --source native \
  --highd /path/to/HighD \
  --ngsim /path/to/NGSIM \
  --dry-run
```

Remove `--dry-run` to extract the selected recordings. A new extraction run requires a new output directory. For interrupted runs, keep the same input files, settings, code version, and output directory, and add `--resume`.

Outputs include `urgent_events.csv`, `complete_evolution_candidates.csv`, `interaction_index.csv`, response audits, reconstruction audits, and a run configuration. Details, source-format requirements, and 100-Car preparation are documented in the [server extraction guide](server_extraction/README_服务器使用.md).

## Evaluation and reproducibility

The larger matched-sample evaluation calibrates on **I-80**, tests on the held-out **US-101** site, and evaluates transfer to **highD**. The following calibrated-CRF values are archived in [`recognition_metrics.csv`](reference_results/recognition_metrics.csv), using the `recognition`, `All`, `initial_matched`, and `tuned_v13` rows:

| Evaluation cohort | Matched pairs | AP | Critical detections | Ordinary-segment alarms |
| --- | ---: | ---: | ---: | ---: |
| US-101 held-out site | 373 | 0.9184 | 321 / 373 | 61 / 373 |
| highD transfer | 202 | 0.9837 | 201 / 202 | 74 / 202 |

These are archived evaluation results, not estimates from the selected visualization cases. Matched samples contain equal numbers of critical and ordinary segments; ordinary-segment alarm proportions do not estimate alarms per hour of naturalistic driving. Existing trajectory-proxy labels are also distinct from independently annotated crash ground truth.

The optional full validation entry point is:

```matlab
R = run_original_paired_validation;
```

It requires the missing package dependencies, the external sample archive configured in `local_paths.json`, and any additional dataset resources required by the archived configuration. It reruns I-80 calibration before evaluation and writes to a separate output location. Historical implementations in `original_validation/` should be enabled through the dedicated entry point to avoid MATLAB path conflicts.

Once the package files are available, regression checks can be run with:

```matlab
startup_urgent_project;
test_urgent_package;
test_urgent_interface;
```

The committed [`package_test_report.json`](outputs/package_test_report.json) records an earlier check of 6 segments and 296 synchronized pair frames, with a maximum archived-score difference of approximately `7.01e-6`. This is a numerical regression record, not a measure of identification accuracy or confirmation that the current incomplete public snapshot runs independently.

## Data attribution, citation, and contact

Selected US-101 examples originate from NGSIM. The full NGSIM, highD, and 100-Car source datasets must be obtained from their providers; their access and usage terms remain applicable. Cite the original datasets when using their samples.

For the scientific method, cite the accompanying manuscript. Until publication details are available, the manuscript and repository can be referenced as:

```bibtex
@misc{zhang2026coupledriskfield,
  author = {Zhang, Hailun and Cheng, Hao and Wang, Jianqiang and
            Yang, Lu and Liu, Ke and Fu, Rui and Zhao, Xiangmo},
  title = {A Coupled Risk Field for Identifying Safety-Critical
           Vehicle Interactions and Characterizing Risk Evolution},
  year = {2026},
  howpublished = {Manuscript and accompanying research repository},
  url = {https://github.com/Hailun-JY/A-Coupled-Risk-Field}
}
```

This snapshot does not include a repository-wide `LICENSE` file. For questions about the method, missing package files, or reuse, please [open a GitHub issue](https://github.com/Hailun-JY/A-Coupled-Risk-Field/issues).
