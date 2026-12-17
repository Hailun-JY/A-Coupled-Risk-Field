# 紧迫车辆交互识别：独立 MATLAB 包

## 1. 这次固定的是哪个模型

主入口使用原配对验证最终保存的三基元版本：车辆占用、相对接近、车身净距冲突。对当前两车状态作恒速短时延拓，逐时刻计算三项场值，再取预测路径上的最大值：

`S(t) = max_tau {1-exp[-2 O(t,tau)-4.5 C(t,tau)-2.5 B(t,tau)]}`，`tau=0:0.1:3.4 s`。

该分数是模型风险指标，不是经概率校准的事故概率。本版本不含三个显式耦合乘积项，也不把道路边缘项或换道接受度加入车对识别分数。候选动作的接受、等待或放弃，不能从该分数单独推断。

依据 `data/frozen_fit` 中的原始保存结果，原流程在 I-80 的595对严格阶段识别样本上搜索了872组参数。当前演示直接使用保存的参数，不重新标定。原运行总计3751对配对样本，其中跟车1800对；这些全量轨迹不随演示包重复复制。原报告另存于 `reference_results`，不要把其指标当成这6个演示片段重新估计出的性能。

| 参数 | 当前值 | 修改位置 |
|---|---:|---|
| 预测时域 | 3.4 s | `ui_config.m` 中 `theta(1)` |
| 三基元权重 | 2、4.5、2.5 | `theta(2:4)` |
| 接近速度中心 | 0.5 m/s | `theta(5)` |
| 横向缓冲 | 0.9 m | `theta(6)` |
| 接近范围 | 30 m | `theta(7)` |
| 净距参考、截断、变化尺度 | 3、14、1.4 m | `theta(8:10)` |
| 归档报警阈值 | 0.730756018007827 | `threshold` |

这些值用于复现已有结果。后续在新自然驾驶或自动驾驶数据上，应先确定训练录制和测试录制，再在训练部分选择参数与阈值。测试部分保持冻结。不能把训练集 AP 当成泛化性能。

## 2. 一次运行

在 MATLAB 中将当前文件夹切换到本包根目录：

```matlab
startup_urgent_project;
[F,S] = run_urgent_demo;                % 三类真实片段及普通对照的时间序列
ui_player('US101_CF_urgent');           % 通用车对播放器
ui_player('US101_LC_urgent');
ui_player('US101_CI_urgent');
run_urgent_real_fields('overview');     % 原真实案例的四场分解总览
run_urgent_real_fields('player','US101_LC');
```

播放器提供时间滑块、播放/暂停和“当前时刻/预测峰值时刻”切换。道路坐标范围在一个片段内固定，车辆按真实长宽与航向绘制。通用接口只有在提供实际标线坐标时才绘制车道线；原真实案例播放器保留原道路资料。图中的预测时刻是当前观测状态的恒速外推，不是未来真实轨迹。

所有结果写入本包 `outputs/demo` 和 `outputs/real_fields`。PNG用于预览，PDF用于矢量输出，FIG可在 MATLAB 中继续编辑。

## 3. 演示数据包括什么

`data/demo_tracks.csv` 有592条车辆状态，对应296个同步车对时刻；`data/demo_pairs.csv` 有6个片段：

| 场景 | 紧迫片段 | 普通对照 |
|---|---|---|
| 跟车 CF | `US101_CF_urgent` | `US101_CF_control` |
| 本车换道 LC | `US101_LC_urgent` | `US101_LC_control` |
| 前车切入 CI | `US101_CI_urgent` | `US101_CI_control` |

数据来自原真实案例演示中的单向重构状态，保留原车辆状态和原标签来源。标签是已有轨迹代理判据的结果，`label_source=existing_trajectory_proxy`；它不代表独立人工确认的事故真值。CI可以作为换道行为的一种角色视角，但仍保留角色，以区分谁横移、谁被切入。

六个片段用于检查、演示和理解模型，不宜作为独立性能评估集。参考时刻原样保留在索引中；它是原样本的比较时刻，不等于每条事件都有一个新发现的紧迫起点。

## 4. 质量处理

原归档重构中有低速状态沿车头反向的小幅速度估计。当前6段的296个同步时刻中，有28个时刻带该标记。默认 `qualityPolicy='flag'` 保留原值并标记，便于复现；不将负值静默改成0。

```matlab
[T,I] = ui_load_data('data/demo_tracks.csv','data/demo_pairs.csv');
C = ui_config();
C.qualityPolicy = 'exclude_reverse';
[F,S] = ui_score_catalog(T,I,C);
```

排除后这些时刻的分数与报警为 NaN。反向判定用速度在车辆航向上的投影，不按世界坐标 `vx<0` 排除正常反向车道。新数据仍需按数据集来源核查这类标记，不能把它等同于全部质量问题。

## 5. 新数据入口与验证

```matlab
% 输入先满足data中两个模板的列规范。
[F,S] = run_urgent_on_csv('my_tracks.csv','my_pairs.csv','my_results','exclude_reverse');
[T,I] = ui_load_data('my_tracks.csv','my_pairs.csv');
ui_player('your_pair_id',T,I);
```

以上操作只评分，不自动生成标签或重新标定。标签未知用NaN，不能把没有明显制动的事件全部标为负例。新数据来源、适配办法和候选提取规则见 `docs/数据接口与后续提取.md`。

```matlab
startup_urgent_project;
test_urgent_package;    % 归档评分复现、坐标刚体变换、质量分流、标签独立
test_urgent_interface;  % 单位/坐标转换、缺帧不插值、几何筛查与分数独立
```

原6段评分与归档的最大差异约 `7.01e-6`。这是复现精度检查，不是识别准确率。

## 6. 原全量验证存档

`original_validation` 保留原根目录 MATLAB/Python 文件与 `matched_sample_validation`。它包含多个历史版本，不应整体加入日常评分路径。原轨迹大文件仍在外部；`local_paths.json` 记录已有归档位置。

`run_original_paired_validation` 是可选的原配对流程入口：会按原流程重新在 I-80 训练子集标定，再固定参数验证，并写入新的输出目录。它不是 `run_urgent_demo` 的必要步骤，本次没有重新执行全量标定。可通过结构体传入原配置字段，如 `followQuotas`、`highdMetaRoot`、`highdToolRoot`、`outputRoot`。运行前核查样本归档和 HighD 外部资料路径。

原型完整实验、补充样本、紧迫子集和机会标注等旧入口保留供追溯；它们的标签口径不同，不能直接合并统计。
