function R = matched_v13_road_layout(C,sample)
% Fixed playback road geometry in the same metric coordinates as archived poses.
if sample.dataset=="highd"
    R=highd_road(C,sample.recording);
elseif sample.dataset=="ngsim"
    R=ngsim_road(sample.site,sample.recording);
else
    error('未配置 %s 的道路几何。',sample.dataset);
end
end

function R=highd_road(C,recording)
name=recording+"_recordingMeta.csv";
file=fullfile(C.highdToolRoot,"data",name);
if ~isfile(file), file=fullfile(C.highdMetaRoot,name); end
assert(isfile(file),'找不到 HighD 录制 %s 的官方道路元数据。',recording);
M=readtable(file,'TextType','string');
assert(height(M)==1 && double(M.id)==str2double(recording),'HighD 道路元数据录制编号不一致。');
upper=parse_marks(M.upperLaneMarkings);
lower=parse_marks(M.lowerLaneMarkings);
assert(upper(end)<lower(1),'HighD 两个行驶方向的标线范围相交。');
R.xLim=C.highdXLim;
R.yLim=[upper(1)-1.5 lower(end)+1.5];
R.yDir='reverse';
R.laneStyle='--';
R.bands=[band(R.xLim,upper),band(R.xLim,lower)];
R.edgeLines=straight_lines(R.xLim,[upper(1),upper(end),lower(1),lower(end)]);
R.laneLines=straight_lines(R.xLim,[upper(2:end-1);lower(2:end-1)]);
end

function values=parse_marks(marking)
% Same semicolon-separated Y entries used by readInVideoCsv and plotHighway.
values=str2double(split(string(marking),';'));
assert(numel(values)>=2 && all(isfinite(values)) && all(diff(values)>0),'HighD 道路标线无效。');
end

function B=band(x,marks)
B=struct('x',x,'lo',repmat(marks(1),1,2),'hi',repmat(marks(end),1,2));
end

function L=straight_lines(x,y)
L=repmat(struct('x',x,'y',[]),numel(y),1);
for k=1:numel(y), L(k).y=[y(k),y(k)]; end
end

function R=ngsim_road(site,recording)
persistent roads
if isempty(roads)
    file=fullfile(fileparts(mfilename('fullpath')),'matched_v13_ngsim_roads.json');
    spec=jsondecode(fileread(file));
    roads=spec.roads;
end
k=find(string({roads.site})==site & string({roads.recording})==recording);
assert(isscalar(k),'找不到 NGSIM %s 录制 %s 的道路配准结果。',site,recording);
R=roads(k);
R.xLim=R.xLim(:).'; R.yLim=R.yLim(:).';
R.yDir='normal';
% Layer 154 already stores the individual painted segments where applicable.
R.laneStyle='-';
end
