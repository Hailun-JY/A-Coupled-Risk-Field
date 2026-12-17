function P = risk_lab_config()
% RISK_LAB_CONFIG  全工程集中参数；改本文件即可。
% 状态 [x,y,vx,vy,heading,length,width]，单位 m、s、rad。
% 原两阶段 v4 的6个数值内核原样保留。以下为演示初值、非数据标定参数。
P = struct();

% ---- (A) 交通环境 / 场景初始状态 [x y vx vy heading L W] ----
P.road.bounds = [1.75 8.75];       % 道路两侧可行驶区外缘，不是中间车道虚线
P.road.laneCenters = [3.50 7.00];  % 两条车道的中心线 y (m)
P.road.divider = 5.25;             % 仅作车道分界线绘图，不贡献物理边界风险
P.road.heading = 0;                % 道路行驶方向 (rad)
P.ego = [19 3.5 21 0 0 4.7 1.8];
P.cf.lead = [38 3.5 13.5 0 0 4.8 1.8];
P.ci.cut  = [31 6.1 17 -1.1 atan2(-1.1,17) 4.8 1.8];
P.lc.lead = [43 3.5 15 0 0 4.8 1.8];
P.lc.frontBlocked = [55 7 23 0 0 4.8 1.8];
P.lc.rearBlocked  = [7 7 24 0 0 4.8 1.8];
P.lc.frontOpen    = [65 7 23 0 0 4.8 1.8];
P.lc.rearOpen     = [-15 7 18 0 0 4.8 1.8];
P.action.brakeDecel = 2.5;         % 制动动作减速度 (m/s^2)
P.action.laneTargetY = 7.0;        % 换道终点横向位置 (m)
P.action.laneDuration = 2.6;      % 平滑换道持续时间 (s)

% ---- (B) 预测 / 动画离散 ----
P.horizon = 2.6;                   % 动画和候选动作的物理时间范围 (s)
P.dt = 0.1;                        % 动作轨迹采样步长 (s)
P.times = (0:P.dt:P.horizon).';
P.grid.xRange = [-10 105];         % x轴视野 (m)，三场景统一便于比较
P.grid.yRange = [0.60 9.90];       % 两个空间视图严格采用的y轴范围 (m)
P.grid.autoFitReal = true;          % 真实轨迹自动视野；false时强制使用上方xRange/yRange
P.grid.dx = 0.40;                  % 空间风险网格x分辨率 (m)；减小会变慢
P.grid.dy = 0.22;                  % 空间风险网格y分辨率 (m)

% ---- (C) 第一阶段：目标车道前后安全余量 ----
P.standstillGap_m = 2.0;           % 静态安全间隙初值 (m)
P.frontResponse_s = 1.0;          % 前车相对接近响应时间 (s)
P.rearResponse_s  = 1.0;          % 后车相对接近响应时间 (s)

% ---- (D) 第二阶段：四源客观风险综合系数 ----
F = struct();
F.weightOccupancy = 1.00;         % 目标车辆空间占用
F.weightEdge = 0.1;              % 道路外缘，旧v4初值为1.00（偏高）
F.weightClosing = 5.00;           % 相对接近
F.weightConflict = 3.00;          % 旋转车身轮廓冲突
F.safeClearance_m = 2.20;         % 冲突参考净距
F.farClearance_m = 10.00;          % 冲突远距截断
F.conflictScale_m = 0.95;         % 冲突距离响应尺度

% ---- (E) 车辆占用核、道路边界核及接近核 ----
C = struct();
C.weightOccupancy = 1;            % 基础场内部系数：最终总场使用F的权重
C.weightEdge = 1;
C.weightInteraction = 1;
C.occupancyPeak = 0.92;
C.occupancyLongBuffer_m = 1.25;
C.occupancyLatBuffer_m = 0.35;
C.edgeMargin_m = 0.16;
C.edgeSharpness_m = 0.18;
C.instantaneousClosing = struct( ...
    'horizon_s',0,'steps',1,'vApp0_mps',1.60, ...
    'vAppScale_mps',0.85,'minApproach_mps',0.20, ...
    'latBuffer_m',0.45,'latSharpness_m',0.38, ...
    'closingRange_m',18.75,'timeDiscount',0);

% 两种风险源的局部空间分布采用同一组可编辑参数。
% 修改这些参数可调节交互核覆盖范围，默认数值与旧版一致。
spatial = struct('speedScale_mps',1.6,'distanceScale_m',15, ...
    'lateralScale_m',0.75,'minLateralClosing_mps',0.15, ...
    'positionBuffer_m',0.50,'endTaper_m',0.70);
C.instantaneousClosing.spatial = spatial;
F.interactionSpatial = spatial;
F.cognitive = C;
P.field = F;

% ---- (F) 画图风格：全部为MATLAB原生 plot/patch/contourf ----
P.plot.colorMap = jet(256);        % 与原v7绘图风格一致
P.plot.levels = linspace(0,1,51);
P.plot.cLim = [0 1];               % 全场景固定色标，不单帧归一化
P.plot.component = 'fullField';    % 可选：occupancy/roadEdge/relativeClosing/bodyConflict
P.plot.fontSize = 11;
P.plot.figPosition = [45 45 1650 920];

P.plot.riskAxesBottom = 0.210;    % 增大此值，C、D 两图一起上移
P.plot.riskAxesHeight = 0.175;    % C、D 两图的首选绘图区高度
P.plot.riskAxesLabelGap_px = 8;   % 时间轴文字与播放控件之间的最小留白

P.plot.showOtherPaths = true;    % 在两个空间视图显示全部目标车的轨迹
P.plot.showAlternativePath = true; % 受控场景显示EGO其余候选动作（虚线）
P.plot.showFutureOtherPaths = true; % 历史实线 + 后续轨迹淡虚线（真实数据为事后回放，不是预测）
P.plot.showVehicleSpeeds = true;    % 两个空间视图中显示每辆车的瞬时速度
P.plot.speedUnit = 'm/s';           % 'm/s' 或 'km/h'
P.plot.speedFontSize = 8;           % 速度标注字号
P.plot.showVelocityArrows = false; % 可选：用箭头表示每辆车的速度方向和相对长度
P.plot.velocityArrowSeconds = 0.30;% 箭头长度 = 当前速度(m/s) * 此时间(s)
P.plot.trackLineWidth = 1.8;       % 各车辆历史轨迹线宽
P.plot.keepMetricAspect = true;    % 推荐true：真实x/y等比例；可通过手动XLim/YLim缩放
P.plot.fastRenderer = true;         % 推荐true：复用image/patch/line句柄；false可使用原contourf慢速方式
P.plot.followEgo = false;           % false: 保留手动缩放；true: 视图按自车纵向位置跟随
P.plot.followWindow_m = 64;         % 跟随视图时的x方向宽度(m)
P.plot.saveFIG = true;
P.plot.saveCSV = true;

% ---- (G) 视频参数 ----
P.video.exportMP4 = false;          % 由播放器按钮触发视频导出
P.video.frameRate = 10;           % 视频帧率（不是仿真步长）
P.video.repeatEachFrame = 1;      % 每个物理时刻重复2帧，放慢播放便于观察
P.video.quality = 95;
P.video.outputDir = fullfile(fileparts(mfilename('fullpath')),'outputs');


% ---- (H) 交互播放器与真实数据接口 ----
P.gui.speed = 1.0;                    % 1x物理时间播放
P.gui.loop = false;                   % 是否循环播放
P.gui.startPaused = true;             % 默认停在第1帧
P.gui.cacheFrames = true;             % 已计算风险矩阵缓存
P.gui.maxCacheFrames = 120;           % 大规模真实轨迹缓存限制
P.gui.precomputeSynthetic = false;   % 默认先显示3个图窗，逐帧按需缓存；true可提前预计算(启动较慢)
P.gui.showRenderRate = false;        % 可设为true以输出刷新耗时
P.real.maxFrames = 350;               % 单事件最多回放帧数
P.real.maxNeighbors = 12;             % 每帧最多邻车数(按距离)
P.real.matchTolerance_s = 0.16;       % 时间同步最近邻容差
P.real.contextRadius_m = 100;         % 邻车显示半径
P.real.dataRoot = 'F:\datasets\ndd_pipeline\processed\ift_interaction_events_v2_cifix';
P.real.highdMetaRoot = '';            % 可设为包含XX_recordingMeta.csv的目录
P.real.recordingMetaFile = '';         % 可直接指定某个XX_recordingMeta.csv
P.real.laneMarkings = [];             % NGSIM/未知道路不预设标线
P.real.roadBounds = [];               % 未知物理路缘 => partialField
P.plot.saveFIG = false;               % 保存Figure使用按钮，避免创建时覆盖

end
