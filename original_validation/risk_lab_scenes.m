function D = risk_lab_scenes(tag,P,options)
% RISK_LAB_SCENES 构建CF/CI/LC受控场景与备选动作。
% 不包含绘图或标定；各场景全用 SI 单位。
% options用于第四节对比工况：leadV/doCutin/cutX/rearV/rearX/...
if nargin<3 || isempty(options),options=struct();end
tag=upper(char(string(tag))); t=P.times; E=P.ego;
road=P.road;
S=struct('ego',E,'others',zeros(0,7), 'roadHeading',road.heading, ...
    'roadLateralBounds',road.bounds);
keepStates=repmat(E,numel(t),1); keepStates(:,1)=E(1)+E(3)*t;
keep=struct('name','keep','kind','keep','states',keepStates, ...
    'targetLaneCenter',NaN,'laneWidth',NaN);
focus=1;
switch tag
    case 'CF'
        S.others=P.cf.lead;
        S.others(3)=pick(options,'leadV',S.others(3));
        S.others(1)=pick(options,'leadX',S.others(1));
        names={'LEAD'};
        brake=make_brake(keep,E,t,P.action.brakeDecel);
        actions=[keep,brake];
    case {'CI','CI_NO_CUTIN'}
        S.others=P.ci.cut;
        S.others(1)=pick(options,'cutX',S.others(1));
        S.others(3)=pick(options,'cutV',S.others(3));
        if strcmp(tag,'CI_NO_CUTIN') || ~pick(options,'doCutin',true)
            S.others(4)=0;S.others(5)=0;
        end
        names={'CUT'};
        brake=make_brake(keep,E,t,P.action.brakeDecel);
        actions=[keep,brake];
    case {'LC','LC_OPEN'}
        if strcmp(tag,'LC')
            O=[P.lc.lead;P.lc.frontBlocked;P.lc.rearBlocked];
        else
            O=[P.lc.lead;P.lc.frontOpen;P.lc.rearOpen];
        end
        O(2,1)=pick(options,'frontX',O(2,1));
        O(3,1)=pick(options,'rearX',O(3,1));
        O(3,3)=pick(options,'rearV',O(3,3));
        S.others=O; names={'LEAD','FRONT','REAR'};
        lane=keep;lane.name='lane_change';lane.kind='lane_change';
        lane.targetLaneCenter=P.action.laneTargetY;
        lane.laneWidth=abs(diff(road.laneCenters));
        duration=pick(options,'laneDuration',P.action.laneDuration);
        u=max(0,min(1,t/duration));
        lane.states(:,2)=E(2)+(lane.targetLaneCenter-E(2))*(3*u.^2-2*u.^3);
        lane.states(:,4)=(lane.targetLaneCenter-E(2))*6*u.*(1-u)/duration;
        lane.states(:,5)=atan2(lane.states(:,4),lane.states(:,3));
        actions=[keep,lane];focus=2;
    otherwise
        error('未知受控场景 %s',tag);
end
D=struct(); D.name=tag; D.mode='synthetic';D.times=t;
D.S=S;D.actions=actions;D.focus=focus;
D.ego=actions(focus).states;D.road=road;
D.others=cell(numel(t),1);D.roles=cell(numel(t),1);
for k=1:numel(t)
    O=S.others; O(:,1:2)=O(:,1:2)+t(k)*O(:,3:4);
    D.others{k}=O;D.roles{k}=names;
end
D.notes='受控数值演示：候选动作不是实际观测，分数不是事故概率';
end

function brake=make_brake(keep,E,t,a)
brake=keep;brake.name='brake';brake.kind='brake';
brake.states(:,1)=E(1)+E(3)*t-0.5*a*t.^2;
brake.states(:,3)=E(3)-a*t;
end

function v=pick(s,key,v)
if isfield(s,key),v=s.(key);end
end
