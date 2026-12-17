function out = interaction_risk_v1(S, P)
% INTERACTION_RISK_V1  简约双车交互场：当前接近强度 × 沿两车连线的旋转空间核。
% 输入 S.ego / S.others 的每行格式为 [x,y,vx,vy,heading,length,width]，单位为 m、s、rad。
% 可选 S.X、S.Y 为 meshgrid 输出；可选 S.roadMask 为同尺寸逻辑矩阵。
% 本函数只用当前已观测状态，不推断驾驶人尚未实施的换道动作。
% 输出是无量纲交互紧迫度，不是事故概率或驾驶人心理风险真值。

if nargin < 2 || isempty(P)
    P = default_parameters();
end
validate_parameters(P);

E = double(S.ego(:).');
O = double(S.others);
if numel(E) ~= 7 || any(~isfinite(E)) || E(6) <= 0 || E(7) <= 0
    error('S.ego 必须是有效的 1×7 车辆状态。');
end
if isempty(O)
    O = zeros(0,7);
end
if size(O,2) ~= 7 || any(~isfinite(O(:))) || any(O(:,6) <= 0) || any(O(:,7) <= 0)
    error('S.others 必须是有效的 N×7 车辆状态。');
end
if isfield(S,'roadHeading') && isfinite(S.roadHeading)
    roadHeading = double(S.roadHeading);
else
    roadHeading = E(5);
end
roadNormal = [-sin(roadHeading), cos(roadHeading)];

hasGrid = isfield(S,'X') && isfield(S,'Y') && ~isempty(S.X) && ~isempty(S.Y);
if hasGrid
    X = double(S.X); Y = double(S.Y);
    if ~isequal(size(X),size(Y)) || any(~isfinite(X(:))) || any(~isfinite(Y(:)))
        error('S.X 与 S.Y 必须是同尺寸的有限数值网格。');
    end
    field = zeros(size(X));
else
    field = [];
end

n = size(O,1);
centerDistance = zeros(n,1); bodyClearance = zeros(n,1);
closingSpeed = zeros(n,1); lateralClearance = zeros(n,1);
lateralClosing = zeros(n,1); pathGate = zeros(n,1);
score = zeros(n,1); axisAngle = zeros(n,1);
for j = 1:n
    T = O(j,:);
    d = T(1:2)-E(1:2);
    L = hypot(d(1),d(2));
    centerDistance(j) = L;
    if L > 1e-6
        axis = d/L;
    else
        axis = [cos(roadHeading),sin(roadHeading)];
    end
    axisAngle(j) = atan2(axis(2),axis(1));

    % 接近速度是两车中心距离的瞬时减小率；只有朝向对方的分量计入。
    closingSpeed(j) = max(0,dot(E(3:4)-T(3:4),axis));
    bodyClearance(j) = rectangle_clearance(E,T);

    % 相邻车道并行超车不是同一交互；需有横向接近才开启邻道通道。
    side = dot(d,roadNormal);
    lateralClearance(j) = max(0,abs(side)-0.5*(E(7)+T(7)));
    lateralClosing(j) = max(0,-sign(side)*dot(T(3:4)-E(3:4),roadNormal));
    if lateralClearance(j) <= 0
        pathGate(j) = 1;
    elseif lateralClosing(j) > P.minLateralClosing_mps
        pathGate(j) = exp(-lateralClearance(j)/P.lateralScale_m);
    else
        pathGate(j) = 0;
    end

    % 两个可解释的尺度分别控制接近速度与车身净距；无需额外耦合系数。
    speedFactor = 1-exp(-closingSpeed(j)/P.speedScale_mps);
    distanceFactor = exp(-bodyClearance(j)/P.distanceScale_m);
    score(j) = min(1,max(0,speedFactor*distanceFactor*pathGate(j)));
    if bodyClearance(j) <= 1e-9
        score(j) = 1;  % 已接触时直接报告几何危险，而不依赖当前速度。
    end
    % 可由短时观测运动外推模块覆写幅值；空间核仍由当前两车连线定义。
    if isfield(S,'scoreOverride') && ~isempty(S.scoreOverride)
        values = double(S.scoreOverride(:));
        if numel(values) ~= n || any(~isfinite(values)) || any(values < 0 | values > 1)
            error('S.scoreOverride 必须是每目标一项的 [0,1] 分数。');
        end
        score(j) = values(j);
    end

    if hasGrid && score(j) > 0
        % s 沿两车连线，w 与其正交；空间核主轴随车辆相对方位旋转。
        mid = 0.5*(E(1:2)+T(1:2));
        s = (X-mid(1))*axis(1)+(Y-mid(2))*axis(2);
        w = -(X-mid(1))*axis(2)+(Y-mid(2))*axis(1);
        sigmaParallel = max(0.5*L,0.25*(E(6)+T(6)));
        sigmaPerp = 0.25*(E(7)+T(7))+P.positionBuffer_m;
        K = exp(-0.5*(s/sigmaParallel).^2-0.5*(w/sigmaPerp).^2);
        % 软窗限制风险热点主要落在两车之间，避免高斯尾部向外无限延伸。
        left = 1./(1+exp(-(s+0.5*L)/P.endTaper_m));
        right = 1./(1+exp(-(0.5*L-s)/P.endTaper_m));
        atMid = 1/(1+exp(-0.5*L/P.endTaper_m));
        K = min(1,K.*left.*right/max(atMid^2,eps));
        field = max(field,score(j)*K);
    end
end

if hasGrid && isfield(S,'roadMask') && ~isempty(S.roadMask)
    if ~isequal(size(S.roadMask),size(field))
        error('S.roadMask 必须与 S.X、S.Y 同尺寸。');
    end
    field(~logical(S.roadMask)) = NaN;
end

out.pairs = table((1:n).',centerDistance,bodyClearance,closingSpeed, ...
    lateralClearance,lateralClosing,pathGate,score,axisAngle, ...
    'VariableNames',{'target_index','center_distance_m','body_clearance_m', ...
    'closing_speed_mps','lateral_clearance_m','lateral_closing_mps', ...
    'path_gate','interaction_score','axis_angle_rad'});
out.score = max([0;score]);
out.field = field;
out.parameters = P;
end

function P = default_parameters()
% 初始物理尺度沿用原核量级；这些值尚未由独立行为标签标定。
P.speedScale_mps = 1.6;
P.distanceScale_m = 15;
P.lateralScale_m = 0.75;
P.minLateralClosing_mps = 0.15;
P.positionBuffer_m = 0.5;
P.endTaper_m = 0.7;
end

function validate_parameters(P)
required = {'speedScale_mps','distanceScale_m','lateralScale_m', ...
    'minLateralClosing_mps','positionBuffer_m','endTaper_m'};
for k = 1:numel(required)
    name = required{k};
    if ~isfield(P,name) || ~isscalar(P.(name)) || ~isfinite(P.(name))
        error('缺少或无效的模型参数：%s',name);
    end
end
if P.speedScale_mps <= 0 || P.distanceScale_m <= 0 || ...
        P.lateralScale_m <= 0 || P.endTaper_m <= 0 || ...
        P.minLateralClosing_mps < 0 || P.positionBuffer_m < 0
    error('尺度参数必须为正，速度下限与位置缓冲必须非负。');
end
end

function d = rectangle_clearance(A,B)
% 使用两车旋转矩形的真实轮廓净距；接触/交叠返回零。
VA = rectangle_vertices(A); VB = rectangle_vertices(B);
if rectangle_overlap(VA,VB)
    d = 0; return;
end
d = inf;
for i = 1:4
    for j = 1:4
        k = mod(j,4)+1;
        d = min(d,point_segment_distance(VA(i,:),VB(j,:),VB(k,:)));
        d = min(d,point_segment_distance(VB(i,:),VA(j,:),VA(k,:)));
    end
end
end

function V = rectangle_vertices(A)
% 将车身坐标中的四角按实测朝向旋转到全局坐标。
local = [-A(6)/2,-A(7)/2;A(6)/2,-A(7)/2; ...
    A(6)/2,A(7)/2;-A(6)/2,A(7)/2];
c = cos(A(5)); s = sin(A(5));
V = local*[c s;-s c]+A(1:2);
end

function yes = rectangle_overlap(A,B)
% 分离轴定理：任意车身边法向存在间隔则两车不相交。
yes = true;
for k = 1:2
    if k == 1, C = A; else, C = B; end
    for i = 1:2
        j = mod(i,4)+1;
        edge = C(j,:)-C(i,:);
        normal = [-edge(2),edge(1)];
        a = A*normal.'; b = B*normal.';
        if max(a) < min(b) || max(b) < min(a)
            yes = false; return;
        end
    end
end
end

function d = point_segment_distance(p,a,b)
% 点到线段的投影裁剪在 [0,1]，再取欧氏距离。
v = b-a;
u = max(0,min(1,dot(p-a,v)/max(dot(v,v),1e-12)));
z = p-(a+u*v);
d = hypot(z(1),z(2));
end
