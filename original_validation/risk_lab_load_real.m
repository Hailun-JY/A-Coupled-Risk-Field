function D=risk_lab_load_real(dataset,csvFile,id,P)
% RISK_LAB_LOAD_REAL  HighD/NGSIM事件轨迹回放适配器。
% 使用 Extract_NDD_IFT_Interactions_v2.py 输出 trajectory_file CSV：
% timestamp,time_rel,agent_id,x,y,vx,vy,heading,length,width,role。
% 也可传入 event_index_all.csv，第二个参数为 event_id；默认首条对应数据集。
%
% 重要：这里是已观察轨迹的事后动态可视化，不是未来风险预测。
% 不从事件最终角色反推驾驶人意图；也不把车道线等同于物理护栏。
if nargin<3,id='';end
rawFile=char(string(csvFile));
if ~isfile(rawFile),error('找不到CSV：%s',rawFile);end
T=readtable(rawFile,'TextType','string');
recordingHint='';
if ismember('trajectory_file',T.Properties.VariableNames)
    mask=true(height(T),1);
    if ismember('dataset',T.Properties.VariableNames)
        mask=contains(lower(string(T.dataset)),lower(string(dataset)));
    end
    if ~isempty(id) && ismember('event_id',T.Properties.VariableNames)
        mask=mask & string(T.event_id)==string(id);
    end
    rows=find(mask);
    if isempty(rows),error('索引中找不到该数据集/事件：%s, %s',dataset,string(id));end
    r=rows(1);id=string(T.subject_id(r));
    if ismember('recording_id',T.Properties.VariableNames)
        recordingHint=char(string(T.recording_id(r)));
    end
    source=char(T.trajectory_file(r));
    source=resolve_export_path(source,rawFile,T,r,P);
    if ~isfile(source),error('索引引用的轨迹CSV不存在：%s',source);end
    fprintf('选择事件 %s，轨迹: %s\n',char(T.event_id(r)),source);
    rawFile=source;T=readtable(source,'TextType','string');
end
vars=T.Properties.VariableNames;
t=get_numeric(T,{'timestamp','time','time_s'},NaN);
if all(~isfinite(t)),t=get_numeric(T,{'time_rel'},NaN);end
idCol=get_string(T,{'agent_id','track_id','trackId','id'},'');
if all(strlength(idCol)==0),error('轨迹缺少 agent_id/id 列');end
x=get_numeric(T,{'x','pos_x','position_x'},NaN);
y=get_numeric(T,{'y','pos_y','position_y'},NaN);
vx=get_numeric(T,{'vx','v_x','xVelocity'},NaN);
vy=get_numeric(T,{'vy','v_y','yVelocity'},NaN);
head=get_numeric(T,{'heading','yaw','psi'},NaN);
L=get_numeric(T,{'length','bbox_length'},NaN);
W=get_numeric(T,{'width','bbox_width'},NaN);
role=get_string(T,{'role','agent_role','track_role'},'');
% 对缺失航向用已观测瞬时速度方向近似，不使用未来位置。
needHead=~isfinite(head) & isfinite(vx) & isfinite(vy);
head(needHead)=atan2(vy(needHead),vx(needHead));
valid=isfinite(t)&isfinite(x)&isfinite(y)&isfinite(vx)&isfinite(vy)& ...
    isfinite(head)&isfinite(L)&isfinite(W)&L>0&W>0;
if nnz(~valid)>0
    warning('忽略 %d 行缺尺寸或运动状态的轨迹；不填造车辆尺寸。',nnz(~valid));
end
t=t(valid); x=x(valid);y=y(valid);vx=vx(valid);vy=vy(valid);
head=head(valid);L=L(valid);W=W(valid);idCol=idCol(valid);role=role(valid);
if isempty(t),error('没有可用的完整车辆状态');end
if strlength(string(id))==0
    ix=find(strcmpi(role,'subject'),1,'first');
    if isempty(ix),error('没有subject角色，需显式指定ego ID');end
    id=idCol(ix);
end
isEgo=(idCol==string(id));
if nnz(isEgo)<2,error('EGO ID=%s 的有效轨迹帧不足2',string(id));end
te=t(isEgo);Ve=[x(isEgo),y(isEgo),vx(isEgo),vy(isEgo),head(isEgo),L(isEgo),W(isEgo)];
[te,ix]=sort(te);Ve=Ve(ix,:);
[te,ia]=unique(te,'stable');Ve=Ve(ia,:);
if numel(te)>P.real.maxFrames
    pick=unique(round(linspace(1,numel(te),P.real.maxFrames)));
    te=te(pick);Ve=Ve(pick,:);
end
D=struct();D.name=sprintf('%s | ego %s',upper(string(dataset)),string(id));
D.mode='observed';D.times=te-te(1);D.ego=Ve;
D.actions=struct([]);D.focus=1;D.S=struct();
D.others=cell(numel(te),1);D.roles=cell(numel(te),1);
allId=unique(idCol,'stable');allId(allId==string(id))=[];
interval=median(diff(te));tol=max(P.real.matchTolerance_s,1.5*interval);
for k=1:numel(te)
    others=zeros(0,7);names={};dists=[];
    for j=1:numel(allId)
        idx=find(idCol==allId(j) & t<=te(k) & t>=te(k)-tol);
        if isempty(idx),continue;end
        [~,closest]=min(te(k)-t(idx));q=idx(closest);
        s=[x(q),y(q),vx(q),vy(q),head(q),L(q),W(q)];
        d=norm(s(1:2)-Ve(k,1:2));
        if d>P.real.contextRadius_m,continue;end
        others(end+1,:)=s;dists(end+1)=d; %#ok<AGROW>
        names{end+1}=sprintf('ID%s',char(allId(j))); %#ok<AGROW>
    end
    if numel(dists)>P.real.maxNeighbors
        [~,order]=sort(dists);order=order(1:P.real.maxNeighbors);
        others=others(order,:);names=names(order);
    end
    D.others{k}=others;D.roles{k}=names;
end
% 地理坐标、采集方向完全以导出CSV为准，不能在此再次英尺转米。
road=struct();road.heading=atan2(median(Ve(:,4)),median(Ve(:,3)));
road.bounds=P.real.roadBounds;road.laneLines=P.real.laneMarkings;
road.divider=NaN;road.laneCenters=[];
% highD recordingMeta 的车道线仅用于显示，物理路缘默认未知。
if strcmpi(dataset,'HIGHD') && ...
        (~isempty(P.real.highdMetaRoot) || ~isempty(P.real.recordingMetaFile))
    if ~isempty(P.real.recordingMetaFile) && isfile(P.real.recordingMetaFile)
        meta=P.real.recordingMetaFile;
    else
        meta=locate_recording_meta(rawFile,P.real.highdMetaRoot,recordingHint);
    end
    if ~isempty(meta)
        lines=read_highd_markings(meta,median(Ve(:,2)));
        if ~isempty(lines),road.laneLines=lines;end
    end
end
D.road=road;
allXY=[Ve(:,1:2)];
for k=1:numel(D.others)
    if ~isempty(D.others{k}),allXY=[allXY;D.others{k}(:,1:2)];end %#ok<AGROW>
end
xBounds=[min(allXY(:,1))-12 max(allXY(:,1))+12];
yBounds=[min(allXY(:,2))-5 max(allXY(:,2))+5];
if numel(road.laneLines)>=2
    yBounds=[min(yBounds(1),min(road.laneLines)-2),max(yBounds(2),max(road.laneLines)+2)];
end
D.view=struct('xRange',xBounds,'yRange',yBounds);
D.notes=sprintf('%s实际轨迹回放：风险按逐帧观察状态计算；无路缘使用partialField；非前瞻预测',upper(dataset));
end

function s=resolve_export_path(s,indexFile,T,r,P)
if isfile(s),return;end
s=char(string(s));p=strrep(s,'\','/');
k=strfind(lower(p),'/events/');
if ~isempty(k)
    tail=p(k(end)+1:end);s=fullfile(fileparts(indexFile),strrep(tail,'/',filesep));
    if isfile(s),return;end
end
if ismember('event_id',T.Properties.VariableNames) && ...
   all(ismember({'event_type','interaction_strength'},T.Properties.VariableNames))
    s=fullfile(fileparts(indexFile),'events',char(T.event_type(r)), ...
        char(T.interaction_strength(r)),'trajectories',[char(T.event_id(r)),'.csv']);
end
end

function out=get_numeric(T,keys,default)
n=height(T);out=repmat(double(default),n,1);
for i=1:numel(keys)
    name=keys{i};if ismember(name,T.Properties.VariableNames)
        v=T.(name);if isnumeric(v),out=double(v);else,out=str2double(string(v));end
        return
    end
end
end
function out=get_string(T,keys,default)
n=height(T);out=repmat(string(default),n,1);
for i=1:numel(keys)
    if ismember(keys{i},T.Properties.VariableNames)
        out=string(T.(keys{i}));return
    end
end
end
function f=locate_recording_meta(csvFile,root,recordingHint)
f='';parts=regexp(recordingHint,'[0-9]{2}', 'match');
if isempty(parts),parts=regexp(csvFile,'([0-9]{2})_', 'tokens');
    if isempty(parts),return;end
    rec=parts{end}{1};
else
    rec=parts{end};
end
candidate=fullfile(root,[rec '_recordingMeta.csv']);
if isfile(candidate),f=candidate;return;end
found=dir(fullfile(root,'**',[rec '_recordingMeta.csv']));
if ~isempty(found),f=fullfile(found(1).folder,found(1).name);end
end
function lines=read_highd_markings(meta,egoY)
lines=[];T=readtable(meta,'TextType','string');
sets={};for k={'upperLaneMarkings','lowerLaneMarkings'}
    nm=k{1};if ismember(nm,T.Properties.VariableNames)
        column=T.(nm);
        vals=regexp(char(string(column(1))),'[-+]?\d+(?:\.\d+)?','match');
        z=str2double(vals);if numel(z)>=2,sets{end+1}=z;end %#ok<AGROW>
    end
end
if isempty(sets),return;end
score=inf(1,numel(sets));
for i=1:numel(sets)
    lo=min(sets{i});hi=max(sets{i});
    if egoY>=lo && egoY<=hi,score(i)=0;
    else,score(i)=min(abs(egoY-lo),abs(egoY-hi));end
end
[~,i]=min(score);lines=sort(sets{i});
if score(i)>4
    warning('recordingMeta车道线与导出坐标不吻合，未采用以防坐标反向。');lines=[];
end
end
