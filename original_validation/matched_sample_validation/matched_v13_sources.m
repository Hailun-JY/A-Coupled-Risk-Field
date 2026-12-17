function [A,R,k] = matched_v13_sources(G,P)
% V13 当前车心的占用、相对接近、车身冲突核及恒速路径峰值。
F=P.field;
C=F.cognitive.instantaneousClosing;
use=G.times<=P.horizon+1e-8;
assert(C.horizon_s==0 && C.steps==1,'本批处理与当前 v13 的瞬时接近核相对应。');
positive=sigmoid(-C.vApp0_mps/C.vAppScale_mps);
vGate=max(0,(sigmoid((G.approach(:,use)-C.vApp0_mps)/C.vAppScale_mps)-positive)/(1-positive));
vGate(G.approach(:,use)<=C.minApproach_mps)=0;
close=vGate.*sigmoid((C.latBuffer_m-G.side(:,use))/C.latSharpness_m).* ...
    exp(-G.distFromBody(:,use)/C.closingRange_m).*G.closingSpatial(:,use);
lo=sigmoid((F.safeClearance_m-F.farClearance_m)/F.conflictScale_m);
hi=sigmoid(F.safeClearance_m/F.conflictScale_m);
d=G.clearance(:,use);
conf=max(0,min(1,(sigmoid((F.safeClearance_m-d)/F.conflictScale_m)-lo)/(hi-lo)));
conf(d>=F.farClearance_m)=0;
A=cat(3,G.occ(:,use),close,conf.*G.conflictSpatial(:,use));
[R,k]=matched_v13_path_score(A,[F.weightOccupancy F.weightClosing F.weightConflict]);
end

function y=sigmoid(x)
y=1./(1+exp(-max(-35,min(35,x))));
end
