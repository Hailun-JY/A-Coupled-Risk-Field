function R = run_matched_v13_validation(C)
% 实际运行 V13 的配对样本识别、参数选择及独立验证。
if nargin<1 || isempty(C), C=matched_v13_config(); end
addpath(C.modelRoot,'-begin');
P=risk_lab_config();
assert(abs(P.dt-C.dt)<1e-10,'V13 与配对轨迹的时间步长须一致。');
[~,native]=matched_v13_params(P);
if isfield(C,'outputRoot')
    output=string(C.outputRoot);
else
    output=fullfile(C.outputBase,string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
end
assert(~isfolder(output),'请指定新的验证输出目录。');
mkdir(output);

[allM,allS]=matched_v13_catalog(C.dataRoot);
M=matched_v13_sample_pairs(allM,C);
S=allS(ismember(allS.match_id,M.match_id),:);
[paired,row]=ismember(S.match_id,M.match_id);
assert(all(paired) && height(S)==2*height(M) && nnz(S.label==1)==height(M));
S.split=M.split(row);
fprintf('读取 %d 对配对轨迹，其中跟车 %d 对。\n',height(M),nnz(M.main_scene=="CarFollowing"));
writetable(M,fullfile(output,"selected_matches.csv"));
writetable(S,fullfile(output,"selected_samples.csv"));

F=matched_v13_read_frames(C.dataRoot,allS,S);
[ok,sampleRow]=ismember(F.sample_id,S.sample_id);
assert(all(ok));
F.sample_row=sampleRow;
F=sortrows(F,{'sample_row','tick'});
[E,O,valid]=matched_v13_states(F);
S.reference_tick=double(S.reference_tick);
first=double(F.tick)==S.reference_tick(F.sample_row);
ref=F(first,:);
[ok,idx]=ismember(S.sample_id,ref.sample_id);
assert(all(ok)&&numel(unique(ref.sample_id))==height(S),'缺少独立的参考帧。');
refRow=find(first);
refRow=refRow(idx);
assert(all(valid(refRow)),'比较锚点必须具备有效单向状态。');

train=S.split=="I80_fit" & S.task=="recognition" & S.match_level=="initial_matched";
grid=(0:round(max([native(1),C.horizons_s])/C.dt))*C.dt;
fprintf('I-80 阶段识别严格配对子集标定 %d 对。\n',nnz(train)/2);
G=matched_v13_geometry(E(refRow(train),:),O(refRow(train),:),grid,P);
check_core(E(refRow(train),:),O(refRow(train),:),P);
[theta,search]=matched_v13_fit(G,S(train,:),P,C);
writetable(search,fullfile(output,"parameter_search.csv"));
tuned=matched_v13_params(P,theta);
check_core(E(refRow(train),:),O(refRow(train),:),tuned);
[~,r1]=matched_v13_sources(G,P);
[~,r2]=matched_v13_sources(G,tuned);
r3=1./(1+G.ttc);
threshold=[matched_v13_threshold(S(train,:),r1),matched_v13_threshold(S(train,:),r2), ...
    matched_v13_threshold(S(train,:),r3)];
sel=search(search.selected,:);
sel.native_threshold=threshold(1);
sel.tuned_threshold=threshold(2);
sel.ttc_score_threshold=threshold(3);
sel.fit_site=C.fitSite;
sel.fit_pairs=nnz(train)/2;
writetable(sel,fullfile(output,"best_parameters.csv"));
save(fullfile(output,"fit_parameters.mat"),'theta','threshold','native','C');
fprintf('搜索了 %d 组参数，I-80 标定宏 AP %.4f。开始验证固定参数。\n',height(search),sel.macro_AP);

iv=find(valid);
values=nan(height(F),7);
grid=(0:round(max(tuned.horizon,P.horizon)/C.dt))*C.dt;
for a=1:C.batchFrames:numel(iv)
    use=iv(a:min(numel(iv),a+C.batchFrames-1));
    q=matched_v13_geometry(E(use,:),O(use,:),grid,P);
    [~,old]=matched_v13_sources(q,P);
    [sources,score,peakStep]=matched_v13_sources(q,tuned);
    values(use,:)=[old,score,q.ttc,sources(:,1,1),sources(:,1,2),sources(:,1,3),reshape(grid(peakStep),[],1)];
end
assert(max(abs(values(refRow(train),1)-r1))<1e-10);
assert(max(abs(values(refRow(train),2)-r2))<1e-10);
scores=S(:,{'sample_id','match_id','task','dataset','recording','site','main_scene', ...
    'original_scene','role','match_level','split','label','evidence','reference_tick','onset_tick','recovery_tick'});
scores.native_score=values(refRow,1);
scores.tuned_score=values(refRow,2);
scores.ttc_2d_causal_s=values(refRow,3);
scores.ttc_baseline_score=1./(1+scores.ttc_2d_causal_s);
scores.tuned_alarm=scores.tuned_score>=threshold(2);
writetable(scores,fullfile(output,"reference_predictions.csv"));
if C.saveTimeSeries
    k=F(:,{'sample_id','tick','time_from_baseline_s','time_from_reference_s', ...
        'longitudinal_gap_m','signed_body_margin_m'});
    waves=[k,array2table(values,'VariableNames',{'native_score','tuned_score','ttc_2d_causal_s', ...
        'instant_occupancy','instant_closing','instant_body_conflict','peak_forecast_time_s'})];
    writetable(waves,fullfile(output,"risk_time_series.csv"));
end
quality=matched_v13_reports(scores,M,F,values,S,threshold,output,C);
manifest=struct('input',string(C.dataRoot),'output',output,'n_pairs',height(M), ...
    'n_following_pairs',nnz(M.main_scene=="CarFollowing"),'n_frames',height(F), ...
    'n_valid_frames',nnz(valid),'fit_site',C.fitSite,'holdout_site',C.testSite, ...
    'n_tested_parameters',height(search),'I80_fit_AP',sel.macro_AP, ...
    'scoring_scope',"single_matched_vehicle_pair_with_no_road_edge");
fileID=fopen(fullfile(output,"run_summary.json"),'w','n','UTF-8');
assert(fileID>=0);
cl=onCleanup(@()fclose(fileID));
fprintf(fileID,'%s\n',jsonencode(manifest,'PrettyPrint',true));
R=struct('outputRoot',output,'parameters',sel,'metrics',quality,'summary',manifest);
fprintf('完成。结果目录 %s\n',output);
end

function check_core(E,O,P)
% 直接核对原 V13 内核，包含矩形交叉、近距、相向和真实帧。
index=unique(round(linspace(1,size(E,1),16)));
a=E(index,:); b=O(index,:);
a=[a;0,0,20,0,0,4.5,1.8;0,0,-20,0,pi,4.5,1.8;0,0,10,0,0,5,1.8];
b=[b;7,2,10,-1,-.1,4.6,1.9;-7,-2,-10,1,pi-.1,4.6,1.9;0,0,0,0,pi/2,5,1.8];
t=P.times(:);
G=matched_v13_geometry(a,b,t,P);
[A,z]=matched_v13_sources(G,P);
for i=1:size(a,1)
    direct=zeros(numel(t),1);
    for j=1:numel(t)
        e=a(i,:); o=b(i,:);
        e(1:2)=e(1:2)+t(j)*e(3:4);
        o(1:2)=o(1:2)+t(j)*o(3:4);
        source=struct('ego',e,'others',o,'roadHeading',double(e(3)<0)*pi);
        f=bounded_risk_field_v4(source,P.field);
        components=reshape(A(i,j,:),1,3);
        assert(max(abs(components-[f.occupancy,f.relativeClosing,f.bodyConflict]))<1e-8, ...
            '配对批处理分量与原版 V13 内核不一致。');
        direct(j)=f.partialField;
    end
    assert(abs(max(direct)-z(i))<1e-8,'路径评分与 V13 原模型不一致。');
end
end
