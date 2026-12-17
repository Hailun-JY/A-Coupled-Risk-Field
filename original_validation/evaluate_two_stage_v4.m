function [opportunity,summary,detail]=evaluate_two_stage_v4(S,actions,times,P)
% EVALUATE_TWO_STAGE_V4  动作前评估换道间隙，给定动作后评估无耦合风险场。
% actions(k).states 为 numel(times)×7 候选轨迹；换道另需 kind、目标车道中心和宽度。
% 等待/放弃是随后观测的行为标签，不能由一个时刻的间隙分数直接伪造。

if nargin<4 || isempty(P),P=defaults();end
times=double(times(:));N=numel(times);A=numel(actions);
if N<2 || any(~isfinite(times)) || times(1)~=0 || any(diff(times)<=0)
    error('times 必须从零开始并严格递增。');
end
opportunity=table();
names=strings(A*N,1);time=zeros(A*N,1);
occ=nan(A*N,1);edge=nan(A*N,1);closing=nan(A*N,1);
conflict=nan(A*N,1);risk=nan(A*N,1);edgeKnown=false(A*N,1);
bodyInside=nan(A*N,1);
O0=double(S.others);
if isempty(O0),O0=zeros(0,7);end
if isfield(S,'otherTrajectories')
    if numel(S.otherTrajectories)~=size(O0,1)
        error('otherTrajectories 数量与目标车不一致。');
    end
end
for a=1:A
    action=actions(a);
    if ~isfield(action,'name') || ~isfield(action,'states') || ...
            ~isequal(size(action.states),[N,7]) || ...
            any(~isfinite(action.states(:)))
        error('候选动作必须提供名称和有效的 N×7 状态轨迹。');
    end
    if norm(double(action.states(1,1:4))-double(S.ego(1:4)))>1e-5
        error('所有候选动作在决策锚点必须共享同一车辆初始状态。');
    end
    if isfield(action,'kind') && string(action.kind)=="lane_change"
        if ~isfield(action,'targetLaneCenter') || ~isfield(action,'laneWidth')
            error('换道候选动作须给出目标车道中心及宽度。');
        end
        gap=candidate_lane_gap_v3(S,action,times, ...
            action.targetLaneCenter,action.laneWidth);
        [reqF,reqR,marginF,marginR,canUse]=gap_margins( ...
            S,action,times,gap,P);
        row=table(string(action.name),gap.first_lane_overlap_s, ...
            gap.front_target_index,gap.front_net_gap_m, ...
            gap.rear_target_index,gap.rear_net_gap_m, ...
            reqF,reqR,marginF,marginR,canUse, ...
            'VariableNames',{'action','first_lane_overlap_s', ...
            'front_target_index','front_net_gap_m','rear_target_index', ...
            'rear_net_gap_m','required_front_m','required_rear_m', ...
            'front_margin_m','rear_margin_m','candidate_gap_feasible'});
        opportunity=[opportunity;row]; %#ok<AGROW>
    end
    for k=1:N
        ix=(a-1)*N+k;
        snap.ego=double(action.states(k,:));snap.others=O0;
        if isfield(S,'otherTrajectories')
            for j=1:size(O0,1)
                Tj=S.otherTrajectories{j};
                if ~isequal(size(Tj),[N,7])
                    error('目标车条件预测轨迹必须与候选时域等长。');
                end
                snap.others(j,:)=double(Tj(k,:));
            end
        else
            snap.others(:,1:2)=O0(:,1:2)+times(k)*O0(:,3:4);
        end
        if isfield(S,'roadHeading'),snap.roadHeading=S.roadHeading;end
        if isfield(S,'roadLateralBounds')
            snap.roadLateralBounds=S.roadLateralBounds;
        end
        C=bounded_risk_field_v4(snap,P.field);
        names(ix)=string(action.name);time(ix)=times(k);
        occ(ix)=C.occupancy;edge(ix)=C.roadEdge;
        closing(ix)=C.relativeClosing;conflict(ix)=C.bodyConflict;
        edgeKnown(ix)=C.edgeObserved;bodyInside(ix)=C.bodyInside;
        if C.edgeObserved,risk(ix)=C.fullField;
        else,risk(ix)=C.partialField;end
    end
end
detail=table(names,time,occ,edge,closing,conflict,risk, ...
    edgeKnown,bodyInside,'VariableNames',{'action','time_s', ...
    'occupancy','road_edge','relative_closing','body_conflict', ...
    'bounded_risk','edge_observed','body_inside'});
meanRisk=nan(A,1);peakRisk=nan(A,1);meanClosing=nan(A,1);
meanConflict=nan(A,1);roadFeasible=nan(A,1);scope=strings(A,1);
for a=1:A
    ix=(a-1)*N+(1:N);
    if all(isfinite(risk(ix)))
        meanRisk(a)=trapz(times,risk(ix))/(times(end)-times(1));
        peakRisk(a)=max(risk(ix));
        meanClosing(a)=trapz(times,closing(ix))/(times(end)-times(1));
        meanConflict(a)=trapz(times,conflict(ix))/(times(end)-times(1));
    end
    if all(edgeKnown(ix))
        scope(a)="full";roadFeasible(a)=double(all(bodyInside(ix)==1));
    else
        scope(a)="partial_without_road_edge";
    end
end
summary=table(string({actions.name}).',scope,meanRisk,peakRisk, ...
    meanClosing,meanConflict,roadFeasible, ...
    'VariableNames',{'action','score_scope','mean_path_risk', ...
    'peak_path_risk','mean_relative_closing','mean_body_conflict', ...
    'road_body_feasible'});
end

function [rf,rr,mf,mr,ok]=gap_margins(S,action,times,gap,P)
rf=NaN;rr=NaN;mf=NaN;mr=NaN;ok=NaN;
if ~isfinite(gap.first_lane_overlap_s),return;end
[~,k]=min(abs(times-gap.first_lane_overlap_s));
E=double(action.states(k,:));
if isfield(S,'roadHeading'),h=S.roadHeading;else,h=E(5);end
u=[cos(h),sin(h)];ve=dot(E(3:4),u);
if isfinite(gap.front_target_index)
    j=gap.front_target_index;vf=dot(S.others(j,3:4),u);
    rf=P.standstillGap_m+P.frontResponse_s*max(ve-vf,0);
    mf=gap.front_net_gap_m-rf;
end
if isfinite(gap.rear_target_index)
    j=gap.rear_target_index;vr=dot(S.others(j,3:4),u);
    rr=P.standstillGap_m+P.rearResponse_s*max(vr-ve,0);
    mr=gap.rear_net_gap_m-rr;
end
if (isfinite(mf) && mf<0) || (isfinite(mr) && mr<0)
    ok=0;
elseif isfinite(mf) && isfinite(mr)
    ok=double(mf>=0 && mr>=0);
end
end

function P=defaults()
% 间隙响应时间是待标定初值；不能把此输出直接当驾驶人接受概率。
P.field=[];
P.standstillGap_m=2.0;
P.frontResponse_s=1.0;
P.rearResponse_s=1.0;
end
