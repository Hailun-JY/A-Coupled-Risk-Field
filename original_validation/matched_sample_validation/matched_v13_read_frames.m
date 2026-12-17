function T = matched_v13_read_frames(root,allSamples,selected,columns)
% 逐录制读取配对轨迹，保留同步帧。每个数据文件按录制写入 Parquet 行组。
if nargin<4, columns=matched_v13_frame_columns(); end
columns=cellstr(string(columns));
[g,file,rec]=findgroups(selected.trace_file,selected.recording);
parts=cell(numel(file),1);
for j=1:numel(file)
    info=selected(g==j,:);
    order=unique(allSamples.recording(allSamples.trace_file==file(j)),'stable');
    i=find(order==rec(j));
    assert(isscalar(i),'录制与配对轨迹文件索引不一致。');
    pathname=fullfile(root,file(j));
    F=parquetread(pathname,'RowGroups',i,'SelectedVariableNames',columns);
    F.sample_id=string(F.sample_id);
    keep=ismember(F.sample_id,info.sample_id);
    if nnz(keep)~=sum(info.evaluation_end_tick-info.clip_start_tick+1)
        % 允许源文件将单个录制写入多个行组的归档格式。
        F=parquetread(pathname,'SelectedVariableNames',columns);
        F.sample_id=string(F.sample_id);
        keep=ismember(F.sample_id,info.sample_id);
    end
    F=F(keep,:);
    assert(height(F)==sum(info.evaluation_end_tick-info.clip_start_tick+1), ...
        '配对轨迹缺帧或索引已失配。');
    parts{j}=F;
end
T=vertcat(parts{:});
end
