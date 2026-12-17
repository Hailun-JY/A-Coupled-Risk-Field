function T=ui_import_csv(file,M)
% 将已重构/传感器状态显式转换为统一车身中心坐标，不能代替原始轨迹重构。
% 必须声明坐标、单位、位置参考点；不根据文件名猜测NGSIM或AD坐标。
assert(all(isfield(M,{'columns','length_unit','time_unit','axis_order','y_sign','position_reference','heading_unit','state_origin'})), ...
    '映射须声明字段、单位、坐标轴、参考点和状态来源。');
assert(any(strcmp(M.state_origin,{'causal_reconstructed','sensor_state','offline_reconstructed'})),'必须说明状态来源。');
names={'recording_id','track_id','time_s','x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m'};
assert(all(isfield(M.columns,names)),'请逐一映射标准列。');
o=detectImportOptions(file,'TextType','string','Encoding','UTF-8');
o=setvartype(o,{M.columns.recording_id,M.columns.track_id},'string');A=readtable(file,o);
T=table();for k=1:numel(names),T.(names{k})=A.(M.columns.(names{k}));end
scale=1;if strcmp(M.length_unit,'ft'),scale=.3048;else,assert(strcmp(M.length_unit,'m'),'长度单位仅支持m或ft。');end
for k={'x_m','y_m','vx_mps','vy_mps','length_m','width_m'},T.(k{1})=double(T.(k{1}))*scale;end
switch M.time_unit
    case 's'
    case 'ms',T.time_s=T.time_s/1000;
    case 'frame',assert(isfield(M,'frame_rate_hz')&&M.frame_rate_hz>0,'帧号需要采样频率。');T.time_s=T.time_s/M.frame_rate_hz;
    otherwise,error('未知时间单位。');
end
if strcmp(M.heading_unit,'deg'),T.heading_rad=deg2rad(T.heading_rad);
else,assert(strcmp(M.heading_unit,'rad'),'航向单位必须是rad或deg。');end
h=[cos(T.heading_rad),sin(T.heading_rad)];
switch M.position_reference
    case 'center'
    case 'front_center',T.x_m=T.x_m-T.length_m/2.*h(:,1);T.y_m=T.y_m-T.length_m/2.*h(:,2);
    case 'rear_center',T.x_m=T.x_m+T.length_m/2.*h(:,1);T.y_m=T.y_m+T.length_m/2.*h(:,2);
    case 'top_left'
        % 仅适用于与原始坐标轴对齐的包围框；length/width始终是物理车长/车宽。
        if strcmp(M.axis_order,'xy')
            T.x_m=T.x_m+T.length_m/2;T.y_m=T.y_m+T.width_m/2;
        else
            T.x_m=T.x_m+T.width_m/2;T.y_m=T.y_m+T.length_m/2;
        end
    otherwise,error('未知位置参考点。');
end
if strcmp(M.axis_order,'yx')
    T{:,{'x_m','y_m'}}=T{:,{'y_m','x_m'}};T{:,{'vx_mps','vy_mps'}}=T{:,{'vy_mps','vx_mps'}};h=h(:,[2 1]);
else,assert(strcmp(M.axis_order,'xy'),'坐标轴只能是xy或yx。');end
assert(ismember(M.y_sign,[-1 1]),'y_sign必须为+1或-1。');
T.y_m=T.y_m*M.y_sign;T.vy_mps=T.vy_mps*M.y_sign;h(:,2)=h(:,2)*M.y_sign;
T.heading_rad=atan2(h(:,2),h(:,1));
T.ready=ones(height(T),1);
if isfield(M.columns,'ready'),T.ready=double(A.(M.columns.ready));end
T.dataset=repmat(string('unspecified'),height(T),1);T.controller=repmat(string('unknown'),height(T),1);
for k={'dataset','controller'}
    if isfield(M.columns,k{1}),T.(k{1})=string(A.(M.columns.(k{1})));end
end
T.state_origin=repmat(string(M.state_origin),height(T),1);
T=sortrows(T,{'recording_id','track_id','time_s'});
assert(height(unique(T(:,{'recording_id','track_id','time_s'})))==height(T),'转换后出现重复状态。');
end
