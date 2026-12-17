function D=risk_lab_evaluate(D,P)
% RISK_LAB_EVALUATE 依据原v4内核计算风险，不在显示层制造风险。
% synthetic：两阶段候选动作及逐时风险；observed：逐帧观察风险。
if strcmp(D.mode,'synthetic')
    [opp,summary,detail]=evaluate_two_stage_v4(D.S,D.actions,D.times,P);
else
    n=numel(D.times); v=nan(n,4);risk=nan(n,1);edgeKnown=false(n,1);
    for k=1:n
        snap=frame_snap(D,k);
        C=bounded_risk_field_v4(snap,P.field);
        v(k,:)=[C.occupancy,C.roadEdge,C.relativeClosing,C.bodyConflict];
        edgeKnown(k)=C.edgeObserved;
        if C.edgeObserved,risk(k)=C.fullField;
        else,risk(k)=C.partialField;end
    end
    detail=table(repmat("observed",n,1),D.times(:),v(:,1),v(:,2),v(:,3),v(:,4),risk,edgeKnown,...
        'VariableNames',{'action','time_s','occupancy','road_edge','relative_closing',...
        'body_conflict','bounded_risk','edge_observed'});
    scope="full";if ~all(edgeKnown),scope="partial_without_road_edge";end
    summary=table("observed",scope,mean(risk,'omitnan'),max(risk),...
        'VariableNames',{'action','score_scope','mean_path_risk','peak_path_risk'});
    opp=table();
end
D.detail=detail; D.summary=summary;D.opportunity=opp;
end

function snap=frame_snap(D,k)
snap.ego=D.ego(k,:);snap.others=D.others{k};
snap.roadHeading=D.road.heading;
if numel(D.road.bounds)==2 && all(isfinite(D.road.bounds))
    snap.roadLateralBounds=D.road.bounds;
end
end
