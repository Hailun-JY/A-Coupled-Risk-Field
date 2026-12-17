function D = load_contextual_interaction(dataRoot, dataset, recordingID, interactionID)
% 读取一条新提取的车对轨迹。事件由数据集、录制号和录制内交互编号共同定位。
arguments
    dataRoot (1,1) string
    dataset (1,1) string
    recordingID (1,1) string
    interactionID (1,1) double {mustBeInteger,mustBePositive}
end
indexPath = fullfile(dataRoot,"interaction_index.csv");
opts = detectImportOptions(indexPath,'TextType','string','Encoding','UTF-8');
opts = setvartype(opts,{'dataset','recording_id','event_type'},'string');
T = readtable(indexPath,opts);
row = T(T.dataset == dataset & T.recording_id == recordingID & T.interaction_id == interactionID,:);
assert(height(row) == 1,'该数据集中没有这条交互编号。');

P = parquetread(fullfile(dataRoot,row.pair_frame_file));
P = sortrows(P(P.interaction_id == interactionID,:),"tick");
X = parquetread(fullfile(dataRoot,row.trajectory_frame_file));
ego = sortrows(X(X.id == row.ego_id & ismember(X.tick,P.tick),:),"tick");
target = sortrows(X(X.id == row.target_id & ismember(X.tick,P.tick),:),"tick");
assert(isequal(ego.tick,P.tick) && isequal(target.tick,P.tick),'车辆帧未正确对齐。');
state = ["x","y","vx","vy","heading","length","width"];
D = struct('interaction',row,'time_s',double(P.tick)/10,...
    'pair',P,'ego',ego,'target',target,'ego_state',double(ego{:,state}),...
    'target_state',double(target{:,state}));
end
