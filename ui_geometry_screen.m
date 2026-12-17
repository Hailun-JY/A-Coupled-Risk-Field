function [E,D]=ui_geometry_screen(F,uncertainty_m,C)
% 几何候选筛查，不调用风险分数、不要求本车出现制动，不生成真实危险标签。
% uncertainty_m必须由位置重构误差给定，是两时刻净距差的噪声界限。
% 完整的几何/响应双分支提取仍以server_extraction中的原程序为准。
if nargin<3,C=ui_config();end
validateattributes(uncertainty_m,{'numeric'},{'scalar','finite','nonnegative'});
ids=unique(F.pair_id,'stable');events=cell(0,1);diagnostics=cell(numel(ids),1);
for m=1:numel(ids)
    q=sortrows(F(F.pair_id==ids(m),:),'time_s');n=height(q);
    if n>1
        dt=median(diff(q.time_s));
        assert(abs(C.trend_s/dt-round(C.trend_s/dt))<1e-5, ...
            '筛查窗口须落在观测采样点上；建议使用提取程序输出的10Hz轨迹。');
    end
    good=q.scorable & ~q.reverse_motion_flag;loss=nan(n,1);observed=false(n,1);
    for k=1:n
        j=find(abs(q.time_s-(q.time_s(k)-C.trend_s))<1e-6,1);
        if ~isempty(j) && all(good(j:k)) && all(diff(q.time_s(j:k))<=C.maxGap_s)
            observed(k)=true;loss(k)=q.clearance_m(j)-q.clearance_m(k);
        end
    end
    short=q.ttc_2d_s>0 & q.ttc_2d_s<=C.geometryHorizon_s;
    evidence=observed & loss>uncertainty_m & q.approach_mps>0 & short;
    % 跨观测缺口必须拆段，缺帧不能被计为连续证据。
    breaks=[true;diff(q.time_s)>C.maxGap_s];
    a=find(evidence & ([true;~evidence(1:end-1)] | breaks));
    for j=reshape(a,1,[])
        k=j;while k<n && evidence(k+1) && ~breaks(k+1),k=k+1;end
        if k-j+1<C.confirmFrames,continue;end
        events{end+1,1}=table(ids(m),q.time_s(j),q.time_s(j+C.confirmFrames-1),q.time_s(k), ...
            uncertainty_m,string('geometry_candidate_not_ground_truth'),'VariableNames', ...
            {'pair_id','contraction_candidate_s','confirmed_evidence_s','last_evidence_s','noise_bound_m','status'}); %#ok<AGROW>
    end
    q.contraction_observable=observed;q.clearance_loss_m=loss;q.geometry_evidence_frame=evidence;
    diagnostics{m}=q;
end
if isempty(events),E=table();else,E=vertcat(events{:});end
D=vertcat(diagnostics{:});
end
