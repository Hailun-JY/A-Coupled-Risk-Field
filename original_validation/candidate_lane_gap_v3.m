function gap = candidate_lane_gap_v3(S,action,times,targetLaneCenter,laneWidth)
% CANDIDATE_LANE_GAP_V3  读取候选换道轨迹首次进入目标车道时的前后车身净间隙。
% 净间隙仅作动作条件诊断；无观测车辆时返回 NaN，不臆造安全或危险标签。

times=double(times(:));
states=double(action.states);
if isempty(times) || ~isequal(size(states),[numel(times),7]) || ...
        any(~isfinite(times)) || any(diff(times)<=0) || ...
        ~isscalar(targetLaneCenter) || ~isfinite(targetLaneCenter) || ...
        ~isscalar(laneWidth) || ~isfinite(laneWidth) || laneWidth<=0
    error('输入时刻、候选轨迹或目标车道几何无效。');
end
if isfield(S,'roadHeading') && isfinite(S.roadHeading)
    rh=double(S.roadHeading);
else
    rh=states(1,5);
end
u=[cos(rh),sin(rh)]; n=[-sin(rh),cos(rh)];
laneLow=targetLaneCenter-laneWidth/2;
laneHigh=targetLaneCenter+laneWidth/2;
q=states(:,1:2)*n.';
delta=states(:,5)-rh;
halfLat=0.5*(states(:,6).*abs(sin(delta))+states(:,7).*abs(cos(delta)));
entry=find(q+halfLat>=laneLow & q-halfLat<=laneHigh,1,'first');

frontIndex=NaN;rearIndex=NaN;frontGap=NaN;rearGap=NaN;
if isempty(entry)
    entryTime=NaN;
else
    entryTime=times(entry); E=states(entry,:);
    egoHalfLong=0.5*(E(6)*abs(cos(E(5)-rh))+E(7)*abs(sin(E(5)-rh)));
    O=double(S.others);
    if isempty(O),O=zeros(0,7);end
    if isfield(S,'otherTrajectories')
        if numel(S.otherTrajectories)~=size(O,1)
            error('其他车辆轨迹与锚点车辆数量不一致。');
        end
        for j=1:size(O,1)
            Tj=S.otherTrajectories{j};
            if ~isequal(size(Tj),size(states))
                error('其他车辆轨迹与候选轨迹长度不一致。');
            end
            O(j,:)=double(Tj(entry,:));
        end
    else
        O(:,1:2)=O(:,1:2)+entryTime*O(:,3:4);
    end
    if ~isempty(O)
        inLane=O(:,1:2)*n.'>=laneLow & O(:,1:2)*n.'<=laneHigh;
        longitudinal=(O(:,1:2)-E(1:2))*u.';
        targetHalfLong=0.5*(O(:,6).*abs(cos(O(:,5)-rh))+ ...
            O(:,7).*abs(sin(O(:,5)-rh)));
        ahead=find(inLane & longitudinal>=0);
        behind=find(inLane & longitudinal<0);
        if ~isempty(ahead)
            [~,z]=min(longitudinal(ahead));frontIndex=ahead(z);
            frontGap=longitudinal(frontIndex)-egoHalfLong-targetHalfLong(frontIndex);
        end
        if ~isempty(behind)
            [~,z]=max(longitudinal(behind));rearIndex=behind(z);
            rearGap=-longitudinal(rearIndex)-egoHalfLong-targetHalfLong(rearIndex);
        end
    end
end
gap=table(string(action.name),entryTime,frontIndex,frontGap,rearIndex,rearGap, ...
    'VariableNames',{'action','first_lane_overlap_s','front_target_index', ...
    'front_net_gap_m','rear_target_index','rear_net_gap_m'});
end
