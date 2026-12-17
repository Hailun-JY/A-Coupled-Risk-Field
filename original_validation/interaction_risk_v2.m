function out = interaction_risk_v2(S,P)
% INTERACTION_RISK_V2  推荐主模型：只保留同一双车对的短时相对接近趋势。
% 预测仅将当前已观测的速度和朝向保持 H 秒，绝不臆测尚未观察到的换道动作。
% 风险幅值来自原已检验的 rclosing 核；空间主轴改为当前两车连线。
% 输出仍是交互紧迫度，不是事故概率、主观感知真值或换道意图预测。

if nargin < 2 || isempty(P)
    P = default_parameters();
end
check_parameters(P);
E = double(S.ego(:).'); O = double(S.others);
if isempty(O), O = zeros(0,7); end
if numel(E) ~= 7 || size(O,2) ~= 7 || ...
        any(~isfinite(E)) || any(~isfinite(O(:)))
    error('ego/others 必须为有效的 [x,y,vx,vy,heading,length,width] 状态。');
end
if isfield(S,'roadHeading') && isfinite(S.roadHeading)
    rh = double(S.roadHeading);
else
    rh = E(5);
end
road = [cos(rh),sin(rh)];
times = linspace(0,P.horizon_s,P.steps);
n = size(O,1); score = zeros(n,1); peakTime = nan(n,1);
for j = 1:n
    T = O(j,:);
    rel0 = T(1:2)-E(1:2);
    s0 = dot(rel0,road);
    for k = 1:numel(times)
        tau = times(k);
        % 仅用锚点已观测速度作恒速外推；两车每一步保持同一对象身份。
        ep = E(1:2)+tau*E(3:4);
        tp = T(1:2)+tau*T(3:4);
        rel = tp-ep; dist = hypot(rel(1),rel(2));
        vapp = max(0,dot(E(3:4)-T(3:4),rel)/max(dist,1e-8));
        st = dot(rel,road);
        if abs(s0) > 0.5 && s0*st < -0.4*abs(s0)
            vapp = 0;  % 已越过对方后不延用原追近方向。
        end
        lat = abs(dot(rel,[-sin(E(5)),cos(E(5))]))-0.5*(E(7)+T(7));
        lateralGate = sigmoid((P.latBuffer_m-lat)/P.latSharpness_m);
        if vapp <= P.minApproach_mps
            velocityGate = 0;
        else
            baseline = sigmoid(-P.vApp0_mps/P.vAppScale_mps);
            velocityGate = max(0,(sigmoid((vapp-P.vApp0_mps)/P.vAppScale_mps) ...
                -baseline)/(1-baseline));
        end
        distanceGate = exp(-max(dist-0.5*(E(6)+T(6)),0)/P.closingRange_m);
        q = max(0,min(1,exp(-P.timeDiscount*tau)* ...
            velocityGate*lateralGate*distanceGate));
        if q > score(j)
            score(j) = q; peakTime(j) = tau;
        end
    end
end

% 与 v1 共用旋转空间核；只覆写每一目标对的幅值，不叠加其他基元。
S2 = S; S2.scoreOverride = score;
% 可选：统一从主脚本传入空间核设置；缺省时仍采用原算法参数。
if isfield(P,'spatial') && ~isempty(P.spatial)
    out = interaction_risk_v1(S2,P.spatial);
else
    out = interaction_risk_v1(S2);
end
out.pairs.peak_forecast_time_s = peakTime;
out.assumption = 'observed_constant_velocity';
out.parameters_closing = P;
end

function P = default_parameters()
% 本组初值取此前 HighD 已选的相对接近核；NGSIM 未参与选择。
P.horizon_s = 2.6;
P.steps = 21;
P.vApp0_mps = 1.6;
P.vAppScale_mps = 0.85;
P.minApproach_mps = 0.20;
P.latBuffer_m = 0.45;
P.latSharpness_m = 0.38;
P.closingRange_m = 18.75;
P.timeDiscount = 0;
end

function check_parameters(P)
need = {'horizon_s','steps','vApp0_mps','vAppScale_mps', ...
    'minApproach_mps','latBuffer_m','latSharpness_m', ...
    'closingRange_m','timeDiscount'};
for k = 1:numel(need)
    if ~isfield(P,need{k}) || ~isscalar(P.(need{k})) || ~isfinite(P.(need{k}))
        error('缺少或无效参数：%s',need{k});
    end
end
if P.horizon_s < 0 || P.steps < 1 || ...
        (P.horizon_s > 0 && P.steps < 2) || P.vAppScale_mps <= 0 || ...
        P.latSharpness_m <= 0 || P.closingRange_m <= 0 || P.timeDiscount < 0
    error('预测时域、步数或尺度参数无效。');
end
end

function y = sigmoid(x)
y = 1./(1+exp(-max(-35,min(35,x))));
end
