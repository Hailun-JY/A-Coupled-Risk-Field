function report=test_urgent_package()
% 测试归档复现、坐标不变性、质量分流及标签独立性，非模型有效性证明。
root=startup_urgent_project();[F,S]=run_urgent_demo(false);
E=readtable(fullfile(root,'data','demo_expected.csv'),'TextType','string');
Q=innerjoin(F(:,{'pair_id','time_s','model_score'}),E,'Keys',{'pair_id','time_s'});
err=max(abs(Q.model_score-Q.archived_score));assert(height(Q)==height(E)&&err<3e-5);
[T,I]=ui_load_data(fullfile(root,'data','demo_tracks.csv'),fullfile(root,'data','demo_pairs.csv'));C=ui_config();
C.qualityPolicy='exclude_reverse';[filtered,~]=ui_score_catalog(T,I,C);
assert(all(isnan(filtered.model_score(filtered.reverse_motion_flag))));
T.controller(:)="AD";[same,~]=ui_score_catalog(T,I,ui_config());
assert(max(abs(same.model_score-F.model_score))<1e-12,'车辆控制类型不能暗中改变评分。');
I.label(:)=NaN;[same,~]=ui_score_catalog(T,I,ui_config());
assert(max(abs(same.model_score-F.model_score))<1e-12,'标签不能参与风险计算。');
v=[0 0 20 0 .1 4.7 1.8];w=[18 2 16 -.5 .08 4.8 1.9];
a=demo_v13_three_primitives('evaluate',v,w);
angle=.72;rot=[cos(angle) sin(angle);-sin(angle) cos(angle)];
for j=1:2
    if j==1,z=v;else,z=w;end
    z(1:2)=z(1:2)*rot+[23 -9];z(3:4)=z(3:4)*rot;z(5)=z(5)+angle;
    if j==1,v2=z;else,w2=z;end
end
b=demo_v13_three_primitives('evaluate',v2,w2);assert(abs(a.score-b.score)<1e-10);
report=struct('frames',height(F),'episodes',height(S),'archive_max_error',err, ...
    'reverse_flagged_frames',nnz(F.reverse_motion_flag),'passed',true);
disp(report);
end
