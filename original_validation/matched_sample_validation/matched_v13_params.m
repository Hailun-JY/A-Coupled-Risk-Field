function [P,theta] = matched_v13_params(P,theta)
% 原 V13 参数与配对标定向量的可逆映射。
% [时域，车辆占用权重，相对接近权重，车身冲突权重，速度阈值，
%  横向缓冲，接近距离尺度，冲突参考净距，远距截断，冲突尺度]
if nargin<1 || isempty(P), P=risk_lab_config(); end
F=P.field;
K=F.cognitive.instantaneousClosing;
if nargin<2 || isempty(theta)
    theta=[P.horizon,F.weightOccupancy,F.weightClosing,F.weightConflict, ...
        K.vApp0_mps,K.latBuffer_m,K.closingRange_m, ...
        F.safeClearance_m,F.farClearance_m,F.conflictScale_m];
    return
end
validateattributes(theta,{'numeric'},{'vector','numel',10,'finite','nonnegative'});
P.horizon=theta(1);
P.times=(0:round(theta(1)/P.dt)).'*P.dt;
F.weightOccupancy=theta(2); F.weightClosing=theta(3); F.weightConflict=theta(4);
K.vApp0_mps=theta(5); K.latBuffer_m=theta(6); K.closingRange_m=theta(7);
F.safeClearance_m=theta(8); F.farClearance_m=theta(9); F.conflictScale_m=theta(10);
F.cognitive.instantaneousClosing=K;
P.field=F;
end
