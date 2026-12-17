function out=bounded_risk_field_v4(S,P)
% BOUNDED_RISK_FIELD_V4  给定当前动作状态的无显式乘积项有界空间场。
% 四个来源为目标车占用、可行驶区外缘、同对象接近及预测车身冲突。
% 冲突在动作轨迹每个时刻按车身净距计算；本函数不读取未来真实轨迹。

if nargin<2 || isempty(P),P=defaults();end
need={'weightOccupancy','weightEdge','weightClosing','weightConflict', ...
    'safeClearance_m','farClearance_m','conflictScale_m'};
for k=1:numel(need)
    if ~isfield(P,need{k}) || ~isscalar(P.(need{k})) || ~isfinite(P.(need{k}))
        error('缺少或无效参数 %s',need{k});
    end
end
if any([P.weightOccupancy,P.weightEdge,P.weightClosing,P.weightConflict]<0) || ...
        P.safeClearance_m<0 || P.farClearance_m<=P.safeClearance_m || ...
        P.conflictScale_m<=0
    error('风险权重或冲突几何参数无效。');
end
if isfield(P,'cognitive') && ~isempty(P.cognitive)
    base=cognitive_risk_field_v3(S,P.cognitive);
else
    base=cognitive_risk_field_v3(S);
end
clearance=double(base.pairScores.body_clearance_m);
far=P.farClearance_m;crit=P.safeClearance_m;scale=P.conflictScale_m;
bottom=sigmoid((crit-far)/scale);
top=sigmoid(crit/scale);
q=max(0,min(1,(sigmoid((crit-clearance)/scale)-bottom)/(top-bottom)));
q(clearance>=far)=0;
S2=S;S2.scoreOverride=q;
if ~isfield(S2,'X') || isempty(S2.X)
    S2.X=S.ego(1);S2.Y=S.ego(2);
end
% 可选：统一从主脚本传入冲突空间核参数；缺省仍沿用原始v4值。
if isfield(P,'interactionSpatial') && ~isempty(P.interactionSpatial)
    conflictKernel=interaction_risk_v1(S2,P.interactionSpatial);
else
    conflictKernel=interaction_risk_v1(S2);
end
conflict=conflictKernel.field;
if base.edgeObserved && isfield(S,'X') && ~isempty(S.X)
    conflict(~isfinite(base.occupancy))=NaN;
end
lambda=P.weightOccupancy*base.occupancy + ...
    P.weightClosing*base.interaction+P.weightConflict*conflict;
partial=1-exp(-lambda);
if base.edgeObserved
    full=1-exp(-(lambda+P.weightEdge*base.edge));
else
    full=nan(size(partial));
end
out=struct('occupancy',base.occupancy,'roadEdge',base.edge, ...
    'relativeClosing',base.interaction,'bodyConflict',conflict, ...
    'partialField',partial,'fullField',full,'edgeObserved',base.edgeObserved, ...
    'bodyInside',base.bodyInside,'conflictPairScores',q, ...
    'pairClearance_m',clearance,'parameters',P);
end

function P=defaults()
% 示意权重不代表驾驶人参数；冲突尺度沿用先前核的量级。
P.weightOccupancy=1;P.weightEdge=1;
P.weightClosing=1;P.weightConflict=1;
P.safeClearance_m=2.2;P.farClearance_m=8.0;
P.conflictScale_m=0.95;
P.cognitive=struct('weightOccupancy',1,'weightEdge',1, ...
    'weightInteraction',1,'occupancyPeak',0.92, ...
    'occupancyLongBuffer_m',1.25,'occupancyLatBuffer_m',0.35, ...
    'edgeMargin_m',0.16,'edgeSharpness_m',0.18, ...
    'instantaneousClosing',struct('horizon_s',0,'steps',1, ...
    'vApp0_mps',1.6,'vAppScale_mps',0.85, ...
    'minApproach_mps',0.20,'latBuffer_m',0.45, ...
    'latSharpness_m',0.38,'closingRange_m',15.0,'timeDiscount',0));
end

function y=sigmoid(x)
y=1./(1+exp(-max(-35,min(35,x))));
end
