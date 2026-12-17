function [T,I]=ui_load_data(trackFile,pairFile)
% 显式保留文本ID；不重采样、不跨缺口插值、不交换横纵坐标。
T=load_one(trackFile,{'recording_id','track_id','dataset','controller','original_recording'});
I=load_one(pairFile,{'pair_id','recording_id','ego_id','target_id','scene','role','label_source', ...
    'dataset','ego_controller','target_controller','original_sample_id'});
required={'recording_id','time_s','track_id','x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m','ready'};
assert(all(ismember(required,T.Properties.VariableNames)),'轨迹缺少标准列，请先按数据接口说明转换。');
required={'pair_id','recording_id','ego_id','target_id','start_s','end_s','reference_s','label','label_source'};
assert(all(ismember(required,I.Properties.VariableNames)),'车对索引缺少标准列。');
assert(height(unique(T(:,{'recording_id','time_s','track_id'})))==height(T),'同车同一时间存在重复状态。');
assert(numel(unique(I.pair_id))==height(I),'pair_id必须唯一。');
assert(all(isfinite(T.time_s)) && all(I.end_s>=I.start_s),'时间或事件边界无效。');
assert(all(ismember(I.label,[0 1]) | isnan(I.label)),'label只允许0、1或NaN。');
T=sortrows(T,{'recording_id','track_id','time_s'});
end

function T=load_one(path,strings)
o=detectImportOptions(path,'TextType','string','Encoding','UTF-8');
use=intersect(o.VariableNames,strings);o=setvartype(o,use,'string');
numeric={'time_s','x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m','ready', ...
    'start_s','end_s','reference_s','onset_s','recovery_s','label'};
o=setvartype(o,intersect(o.VariableNames,numeric),'double');
T=readtable(path,o);
end
