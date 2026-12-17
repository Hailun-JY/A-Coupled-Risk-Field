# 高速公路紧迫车辆交互提取

程序从原始录制或上一版的标准化轨迹出发，独立重建跟车、换道和切入片段。确认同一车对的安全余量在短时间内缩小后，几何冲突证据和可归属的避险响应证据任一成立即可列为紧迫候选。输出包括候选、观测完整的稳定对照候选、数据不足的车对和逐帧证据。

## 在服务器运行

解压后在程序目录运行。主程序支持 Python 3.10 及以上版本，建议使用一个独立环境。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt

# 检查文件识别，不创建输出
bash run_urgent_interactions.sh --dry-run

# 先处理一段 HighD 和一段 I-80
bash run_urgent_interactions.sh --recording 01 --recording trajectories-0400-0415

# 全量提取
bash run_urgent_interactions.sh
```

沿用旧服务器根目录 `/data/datasets/trajdata`。默认从该目录下的 `ndd_pipeline/HighD`、`ndd_pipeline/NGSIM` 读取官方数据，缺少相应录制时可从 `ndd_pipeline/processed/standardized_tracks` 读旧标准化 CSV。默认输出到 `ndd_pipeline/processed/urgent_vehicle_interactions/<UTC时间>`。运行清单记录每个录制实际使用的来源。

NGSIM 建议使用完整的官方 TXT。同名 TXT 和 CSV 同时存在时优先 TXT。本机六份 NGSIM CSV 均只有 1,048,575 行，每份都少于同名官方 TXT。逐帧核查 US‑101 的 `trajectories-0750am-0805am`，共有帧的坐标一致，CSV 少了 132,023 行。达到该行数的 NGSIM CSV 会在 `reconstruction_audit.csv` 中标为 `possible_csv_row_cap`，应以官方 TXT 的覆盖范围核对。

```bash
# 原始数据与输出在其他位置
OUTPUT_ROOT=/data/datasets/trajdata/ndd_pipeline/processed/urgent_vehicle_interactions/main \
  bash run_urgent_interactions.sh --source native --highd /path/to/HighD --ngsim /path/to/NGSIM

# 服务器只有上一版标准化结果
bash run_urgent_interactions.sh --source standardized

# 继续中断的任务，沿用完全相同的输入、筛选选项和输出目录
OUTPUT_ROOT=/data/datasets/trajdata/ndd_pipeline/processed/urgent_vehicle_interactions/main \
  bash run_urgent_interactions.sh --source native --highd /path/to/HighD --ngsim /path/to/NGSIM --resume
```

可用 `DATA_ROOT` 和 `PYTHON_BIN` 指定服务器根目录和 Python。指定 `--dataset highd` 或 `--dataset ngsim` 可单独处理一个数据集。每段录制写完后才登记完成。单个任务应使用独立的输出目录。默认保留所有逐帧数据。空间有限时可用 `--skip-pair-frames`，逐车重构轨迹和事件索引仍会保存。

## 输入格式与轨迹重构

- HighD 原始目录需要每段录制的 `*_tracks.csv`、`*_tracksMeta.csv` 和 `*_recordingMeta.csv`。用官方行驶方向、标线和车道号辅助检查换道。将原始包围框左上坐标换算为中心。
- NGSIM 读取 I‑80 和 US‑101 的 `trajectories-*.txt` 或带原始列名的 `trajectories-*.csv`。兼容两站点 CSV 的 `Preceding` 和 `Preceeding`。沿道路纵向取 `Local_Y`，将车头参考点移到车身中心。横向取 `-Local_X`，英尺统一换为米。旧标准化 CSV 的 NGSIM `x` 列是横向位置，`y` 列是纵向位置，已用对应换算处理。新程序从位置重算运动状态。NGSIM 缺少同口径标线时，按每辆车的车道内横向位置估计车道中心，来源保存在 `lane_centres.csv`。
- 参考 Jiao 等的逐车状态重构和目标同步思路。上方轨迹已有位置观测，采用白噪声跃度驱动的恒加速度状态模型。每段录制按纵向、横向分别估计观测误差和过程噪声。用四个邻点对中心位置的局部拟合残差为观测噪声设下限。NGSIM 另约束可跟踪的最短运动时标，避免把位置抖动解释为真实速度和加速度。过大的滤波创新会被标记，证据判定跳过受影响的观测。
- 输出统一为 10 Hz。原始位置、离线平滑结果和 `*_causal` 单向状态同时保存。不同车辆以同一时间刻同步，转换为 10 Hz 后仍保留原始轨迹分段，原始缺口两侧不会并成一个连续车对。因果列仅从当前及更早的该车位置更新。若用于严格的实时外推测试，滤波参数也应从测试录像之外或预测时刻以前估计。

## 紧迫候选的判定

1. **锁定车辆对。** 跟车使用同车道且可同步核对的报告前车。换道在相邻车道的真实横移阶段内检查原车道前后车与目标车道前车。切入以目标车道后车为本车、切入车辆为交互对象。查不到有效邻车编号时，在该帧的同向同车道车辆中核对最近前车或后车。索引保存车辆编号、角色来源和横移阶段的完整性。
2. **确认余量在缩小。** 在同车对的连续观测内比较两个时刻的纵向或横向车身投影间隙。间隙减少须超过按位置误差确定的界限，且该方向仍有接近趋势。也可由二维碰撞时间的变化确认时间余量缩小，即早先估计的最早可能接触时刻比当前较保守的接触时刻更远。只凭小净距或单帧抖动无法通过这一步。
3. **核对几何证据。** 对当时的相对速度与航向作短时延拓。使用分离轴求两个旋转矩形最早可能重叠的时刻，因而前后占用与横向占用必须在同一时刻成立。正的二维 TTC 落在指定时域内并持续达到确认帧数时形成几何证据。程序同时输出名义 TTC、扩大车身投影的更早接触估计和收紧投影的更保守估计。后两者考虑平移估计误差，航向采用当时估计值。
4. **核对响应证据。** 把新发纵向减速或横向动作与同录制、相近车速的正常运动相比。动作强度及其变化需达到背景分布的尾部，速度变化也需超过估计误差。用响应前的一侧状态外推，与观测到动作后的运动进行比较，核对动作是否能为潜在对象增加车身余量。对当时可见、状态可用的同向周车检查备选对象。仅有一个对象满足这些条件、两车都持续可见，且该车对在动作前已有安全余量收缩，才关联到紧迫候选。同一动作有多个合理对象时，结果保留在响应审计中。
5. **逐段记录形成与缓解。** 首次可确认余量缩小的帧与参与比较的较早帧分别保存。几何证据、响应起始、最小车身余量和缓解均有自己的时间字段。缓解需要连续可见、余量停止显著缩小，并且更保守的核查显示短时投影无重叠。相邻证据之间没有可确认缓解时合并为一段。轨迹截断时保留时间边界和缺失状态。

两个证据分支可以独立成立。`response` 类允许及时避险后仍留有净距的事件。逐帧数据和响应审计用于核对自动标注。观测轨迹能支持“对该车对的避险响应候选”，驾驶人意图仍需独立证据。二维 TTC 外推也属于冲突代理。

| 选项 | 初始设置及作用 |
| --- | --- |
| `--geometry-horizon-s` | 4.2 s，沿用 Jiao 等 HighD 演示的二维 TTC 参考值，作为短时外推上限。事件时长由实际起止确定 |
| `--trend-s`、`--confirm-frames` | 0.5 s、3 点，用于比较余量和抑制单帧误判，实际采样间隔为 0.1 s |
| `--noise-multiplier` | 1.96，用于构造保守的噪声界限，考虑相邻帧误差依赖时应结合实测质量复核 |
| `--ngsim-min-motion-scale-s` | 0.30 s，以 NGSIM 的 10 Hz 采样约束过程噪声，实际观测误差与滤波强度见审计表 |
| `--response-tail` | 0.05，按每段录制的速度分组估计背景加速度和加速度变化的尾部阈值 |
| `--ttc-confirmation` | `nominal` 使用名义 TTC，`contracted` 要求在收紧投影下仍出现短时重叠，可用于敏感性核查 |

这些初值用于复现候选筛查。论文正式统计时，可更换输出目录，将 3.0 s 与 4.2 s、不同趋势窗口、名义与收紧投影的样本结果并列，说明结论对设置是否敏感。本文判据不使用 V13 风险值、2.6 s 固定事件窗口、1.0 m 固定近距标签或 Jiao 强度阈值来决定入选。

## 输出文件

| 文件 | 用途 |
| --- | --- |
| `urgent_events.csv` | 紧迫候选分段，含 `geometry`、`response` 和 `geometry_and_response`，以及各时刻、收缩方向和响应编号 |
| `complete_evolution_candidates.csv` | 在同一动作阶段内观测到从未收缩转为收缩，且后来观测到缓解的候选 |
| `interaction_index.csv` | 全量连续车对及文件索引。稳定对照从 `stable_control_candidate` 中按相近初始净距、相对速度和场景筛选。证据不足的车对单独标记 |
| `response_audit.csv`、`response_calibration.csv` | 响应对象归属、备选对象、响应的余量增益与背景阈值 |
| `maneuvers.csv`、`lane_centres.csv` | 横移阶段及车道中心来源 |
| `reconstruction_audit.csv`、`run_config.json` | 输入路径、噪声、有效帧、异常点与复现配置 |
| `sample_counts.csv`、`run_summary.json` | 按数据集、场景和证据汇总 |
| `recordings/<dataset>/<recording>/*.parquet` | Snappy 压缩的逐帧车对和车辆轨迹 |

用 `dataset + recording + interaction_id` 定位车对。对同一车对中的不同候选再用 `event_id` 区分。车辆轨迹以 `id + tick` 查询。时间为 `tick / 10`。NGSIM 原始录制还可由 `clock_origin_ms + 100*tick` 查回 Global_Time。用于评估响应前识别时，应使用单向的预测输入，离线重构用于标注实际演化和回放。

## 使用 100‑Car 作为外部参考

本模块单独输出 100‑Car 视频事件的严重程度、事件时间范围、Jiao 仓库匹配的雷达目标和重构轨迹。它也报告该视频时段内是否出现短二维 TTC。本地目录如已有 `MatchedEvents`，可直接读取完成的配对结果。只有原始数据时，程序在指定输出目录下重跑 Jiao 的预处理、EKF 和目标匹配。

```bash
python -m pip install -r requirements-100car.txt
python check_100car_reference.py \
  --repository /path/to/Reconstruct100CarNDSData-main \
  --output /path/to/output/100car_reference

# 或者只读取已生成的配对文件
python check_100car_reference.py --matched /path/to/MatchedEvents --output /path/to/output/100car_from_matches
```

视频严重度与雷达对象来自不同依据。碰撞、近失的事件严重度沿用原始视频表，具体车辆仍需核对雷达匹配。此处的事件库是已筛选的碰撞和近失，可用于外部回放评估，对照 PR‑AUC 或误报率还需要额外的稳定交互样本。

## 本机试跑记录

HighD 原始录制 12、26 与 NGSIM I‑80 的 0400–0415、US‑101 的 0750–0805 官方 TXT 完成试跑。共提取 24,777 条同步车对和 3,560 段候选。其中仅几何证据 3,485 段，仅响应证据 64 段，两项证据均有 11 段。2,679 段具备形成与缓解的连续观测。另验证原始 CSV、旧标准化 CSV 和断点续跑入口。上述计数来自试跑录制。

本地 100‑Car 原始数据经 Jiao 的流程重构后，匹配到 169 个近失和 11 个碰撞事件。排除 1 个目标类型无法确认的近失后，外部参考表包含 168 个近失和 11 个碰撞事件。

- [Jiao 等的 HighD 冲突筛查参考代码](https://github.com/Yiru-Jiao/UnifiedConflictDetection/blob/401f26d3a73b410342fc28f3fb1b87329cab7d94/Demonstration/IntensityEvaluation/lane_change_selection.py)
- [Jiao 的 100‑Car 轨迹重构与目标匹配](https://github.com/Yiru-Jiao/Reconstruct100CarNDSData/tree/a9db69192bbc2c9c743b7a8a2d7687671159c0e4)
