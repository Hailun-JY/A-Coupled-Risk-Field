function report=test_urgent_interface()
% 验证时间/坐标/参考点转换、缺帧处理和筛查标签独立性。
root=startup_urgent_project();M=jsondecode(fileread(fullfile(root,'data','import_mapping_example.json')));
[T,I]=ui_load_data(fullfile(root,'data','demo_tracks.csv'),fullfile(root,'data','demo_pairs.csv'));
imported=ui_import_csv(fullfile(root,'data','demo_tracks.csv'),M);
original=sortrows(T,{'recording_id','track_id','time_s'});
cols={'x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m','time_s'};
assert(max(abs(imported{:,cols}-original{:,cols}),[],'all')<1e-10);
temp=[tempname '.csv'];cleanup=onCleanup(@()remove_temp(temp));
a=table("r","7",1000,10/.3048,20/.3048,0,5/.3048,90,4/.3048,2/.3048, ...
    'VariableNames',{'recording_id','track_id','time_s','x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m'});
    writetable(a,temp);M.columns=rmfield(M.columns,{'ready','dataset','controller'});
    M.length_unit='ft';M.time_unit='ms';M.heading_unit='deg';
M.position_reference='front_center';M.axis_order='yx';M.y_sign=-1;
z=ui_import_csv(temp,M);
assert(max(abs(z{1,cols}-[18 -10 5 0 0 4 2 1]))<1e-10);
M.position_reference='top_left';z=ui_import_csv(temp,M);
assert(abs(z.x_m-22)<1e-10&&abs(z.y_m+11)<1e-10);
% 标准车对同步只取两车共有观测，不跨缺口插值。
one=I(1,:);v=ui_pair_rows(T,one);
row=find(T.recording_id==one.recording_id&T.track_id==one.target_id&T.time_s==v.time_s(3),1);
assert(~isempty(row));trimmed=T;trimmed(row,:)=[];w=ui_pair_rows(trimmed,one);
assert(height(w)==height(v)-1&&~any(w.time_s==v.time_s(3)));
% 几何候选使用运动余量，模型分数不能改变该分支。
C=ui_config();t=(0:.1:2)';n=numel(t);
f=table(repmat("synthetic",n,1),t,true(n,1),false(n,1),12-2*t, ...
    2*ones(n,1),3*ones(n,1),zeros(n,1),'VariableNames', ...
    {'pair_id','time_s','scorable','reverse_motion_flag','clearance_m','approach_mps','ttc_2d_s','model_score'});
[e,~]=ui_geometry_screen(f,.2,C);assert(height(e)==1);
f.model_score(:)=1;[e2,~]=ui_geometry_screen(f,.2,C);assert(isequal(e,e2));
f.reverse_motion_flag(:)=true;[e3,~]=ui_geometry_screen(f,.2,C);assert(isempty(e3));
report=struct('identity_mapping',true,'feet_front_axis_mapping',true, ...
    'missing_frame_no_interpolation',true,'screen_score_independent',true,'passed',true);disp(report);
end
function remove_temp(path)
if isfile(path),delete(path);end
end
