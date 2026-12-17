function out = cognitive_risk_field_v3(S,P)
% COGNITIVE_RISK_FIELD_V3  空间基础场 + 双车动态交互的三来源客观场。
% 输入车辆行：[x,y,vx,vy,heading,length,width]，道路边界用 S.roadLateralBounds 表示。
% 道路边界坐标为 p·[-sin(roadHeading),cos(roadHeading)] 的上下限。
% S.X、S.Y 可选；无网格时仍计算 EGO 中心处的三分量与总值。
% 本函数仅描述风险线索，不直接预测驾驶人最终选择或事故概率。

if nargin < 2 || isempty(P), P = local_defaults(); end
check_inputs(S,P);
E = double(S.ego(:).'); O = double(S.others);
if isempty(O), O = zeros(0,7); end
if isfield(S,'roadHeading') && isfinite(S.roadHeading)
    rh = double(S.roadHeading);
else
    rh = E(5);
end
normal = [-sin(rh),cos(rh)];
hasGrid = isfield(S,'X') && isfield(S,'Y') && ~isempty(S.X);
if hasGrid
    X = double(S.X); Y = double(S.Y);
else
    X = E(1); Y = E(2);
end
if ~isequal(size(X),size(Y)), error('X/Y 网格尺寸不一致。'); end

% 目标车占用是基础空间线索：每辆车一个沿其朝向的椭圆核，取最强者。
occ = zeros(size(X));
for j = 1:size(O,1)
    T = O(j,:); axis = [cos(T(5)),sin(T(5))];
    dx = X-T(1); dy = Y-T(2);
    along = dx*axis(1)+dy*axis(2);
    across = -dx*axis(2)+dy*axis(1);
    sigmaL = 0.5*(E(6)+T(6))+P.occupancyLongBuffer_m;
    sigmaW = 0.5*(E(7)+T(7))+P.occupancyLatBuffer_m;
    kernel = P.occupancyPeak*exp(-0.5*((along/sigmaL).^2+(across/sigmaW).^2));
    occ = max(occ,kernel);
end

% 道路外缘按可行驶区外边线计算；缺少真实边界时显式标记为缺测。
edgeObserved = isfield(S,'roadLateralBounds') && ...
    numel(S.roadLateralBounds)==2 && all(isfinite(S.roadLateralBounds));
if edgeObserved
    bounds = sort(double(S.roadLateralBounds(:).'));
    q = X*normal(1)+Y*normal(2);
    centerInside = q>=bounds(1) & q<=bounds(2);
    % 车辆转向时，纵向车长也会投影到道路横向；用旋转矩形的半宽求实际车身余量。
    angleToRoad = E(5)-rh;
    bodyHalfWidth = 0.5*(E(6)*abs(sin(angleToRoad))+E(7)*abs(cos(angleToRoad)));
    edgeDistance = min(q-bounds(1),bounds(2)-q)-bodyHalfWidth;
    bodyInside = edgeDistance>=0;
    edge = sigmoid((P.edgeMargin_m-edgeDistance)/P.edgeSharpness_m);
else
    centerInside = true(size(X));
    bodyInside = nan(size(X));
    edge = nan(size(X));
end

% 动态交互仅取同一目标对当前瞬时接近；动作比较会沿候选轨迹逐时重复本计算。
S2.ego = E; S2.others = O; S2.roadHeading = rh;
S2.X = X; S2.Y = Y;
I = interaction_risk_v2(S2,P.instantaneousClosing);
interaction = I.field;
if edgeObserved && hasGrid
    % 图件只显示可行驶区内的风险；道路外透明而不涂低风险蓝色。
    occ(~centerInside)=NaN;
    edge(~centerInside)=NaN;
    interaction(~centerInside)=NaN;
end

% 三类风险线索相加后映射到 [0,1]；不加入额外乘积耦合。
partialLambda = P.weightOccupancy*occ+P.weightInteraction*interaction;
partial = 1-exp(-partialLambda);
if edgeObserved
    total = 1-exp(-(partialLambda+P.weightEdge*edge));
    if hasGrid
        % 只在绘图网格上隐藏路外颜色；候选车身中心越界仍给出数值和不可行标记。
        total(~centerInside) = NaN;
        partial(~centerInside) = NaN;
    end
else
    total = nan(size(X));
end
if ~hasGrid
    out.atEgo = struct('occupancy',occ,'edge',edge,'interaction',interaction, ...
        'partialRisk',partial,'fullRisk',total,'centerInside',centerInside, ...
        'bodyInside',bodyInside);
else
    out.atEgo = [];
end
out.occupancy = occ;
out.edge = edge;
out.interaction = interaction;
out.partialField = partial;
out.fullField = total;
out.edgeObserved = edgeObserved;
out.bodyInside = bodyInside;
out.pairScores = I.pairs;
out.parameters = P;
end

function P = local_defaults()
% 几何尺度沿用先前示意量级；三项权重暂统一置 1，待行为数据标定。
P.weightOccupancy = 1;
P.weightEdge = 1;
P.weightInteraction = 1;
P.occupancyPeak = 0.92;
P.occupancyLongBuffer_m = 1.25;
P.occupancyLatBuffer_m = 0.35;
P.edgeMargin_m = 0.16;
P.edgeSharpness_m = 0.18;
P.instantaneousClosing = struct('horizon_s',0,'steps',1, ...
    'vApp0_mps',1.6,'vAppScale_mps',0.85,'minApproach_mps',0.20, ...
    'latBuffer_m',0.45,'latSharpness_m',0.38, ...
    'closingRange_m',18.75,'timeDiscount',0);
end

function check_inputs(S,P)
if ~isfield(S,'ego') || ~isfield(S,'others')
    error('S 必须含 ego 和 others。');
end
E = double(S.ego(:).'); O = double(S.others);
if isempty(O), O = zeros(0,7); end
if numel(E)~=7 || size(O,2)~=7 || any(~isfinite(E)) || ...
        any(~isfinite(O(:))) || E(6)<=0 || E(7)<=0 || ...
        any(O(:,6)<=0) || any(O(:,7)<=0)
    error('车辆状态必须为有效的 [x,y,vx,vy,heading,length,width]。');
end
need = {'weightOccupancy','weightEdge','weightInteraction', ...
    'occupancyPeak','occupancyLongBuffer_m','occupancyLatBuffer_m', ...
    'edgeMargin_m','edgeSharpness_m','instantaneousClosing'};
for k=1:numel(need)
    if ~isfield(P,need{k}), error('缺少参数 %s',need{k}); end
end
if any([P.weightOccupancy,P.weightEdge,P.weightInteraction]<0) || ...
        P.occupancyPeak<0 || P.occupancyPeak>1 || ...
        P.occupancyLongBuffer_m<0 || P.occupancyLatBuffer_m<0 || ...
        P.edgeSharpness_m<=0
    error('风险权重和几何尺度必须非负，边界陡峭度须为正。');
end
end

function y = sigmoid(x)
y = 1./(1+exp(-max(-35,min(35,x))));
end
