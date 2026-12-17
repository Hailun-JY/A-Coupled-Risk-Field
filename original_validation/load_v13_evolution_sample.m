function D = load_v13_evolution_sample(dataRoot, eventID)
% 从已整理的数据包读取某个事件的所有锁定车辆对和逐时刻状态。
% dataRoot 指向包含 vehicle_pairs.csv 的结果目录。
f = fullfile(dataRoot, "vehicle_pairs.csv");
opts = detectImportOptions(f, 'TextType', 'string', 'Encoding', 'UTF-8');
opts = setvartype(opts, {'event_id','recording_id','mat_file','target_role'}, 'string');
T = readtable(f, opts);
Q = T(T.event_id == string(eventID), :);
assert(~isempty(Q), '该事件在数据包中没有可读取的车辆对。');
assert(numel(unique(Q.mat_file)) == 1, '一个事件的车辆对必须来自同一录制分片。');

S = load(fullfile(dataRoot, Q.mat_file(1)));
D = struct();
D.pairs = Q;
D.time_s = S.time_s;
D.state_columns = string(S.state_columns);
D.signal_columns = string(S.signal_columns);
% 矩阵列索引沿用 MATLAB 的 1 起始约定。
columns = Q.mat_column;
blocks = ["ego_raw", "target_raw", "ego_filtered", "target_filtered", ...
    "ego_axis_center_raw", "target_axis_center_raw", "ego_axis_center_filtered", ...
    "target_axis_center_filtered", "pair_raw", "pair_filtered"];
for name = blocks
    block = S.(name);
    D.(name) = double(block(:, :, columns));
end
D.ego_filter_full_support = logical(S.ego_filter_full_support(:, columns));
D.target_filter_full_support = logical(S.target_filter_full_support(:, columns));
end
