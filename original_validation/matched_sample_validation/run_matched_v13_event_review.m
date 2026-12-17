function root = run_matched_v13_event_review(resultRoot,C)
% 复核已评分车对的角色、参考帧和可观测回放时长。沿用既有参数与阈值。
if nargin<2 || isempty(C), C=matched_v13_config(); end
addpath(C.modelRoot,'-begin');
root=fullfile(resultRoot,"event_review");
[~,allS,~,archive]=matched_v13_catalog(C.dataRoot);
R=readtable(fullfile(resultRoot,"reference_predictions.csv"),'TextType','string');
[found,ix]=ismember(R.sample_id,allS.sample_id);
assert(all(found),'评分结果中含有原配对目录缺失的样本。');
S=allS(ix,:);
W=matched_v13_event_windows(archive,S,C);
Q=playback_summary(W,C.dt);
if ~isfolder(root), mkdir(root); end
writetable(Q,fullfile(root,"playback_window_summary.csv"));
writetable(W,fullfile(root,"playback_windows.csv"));

lateral=S.original_scene~="CarFollowing";
L=R(lateral,:); s=S(lateral,:); w=W(lateral,:);
frames=matched_v13_read_frames(C.dataRoot,allS,s);
[found,ix]=ismember(frames.sample_id,s.sample_id);
assert(all(found));
ref=frames(double(frames.tick)==s.reference_tick(ix),:);
[found,ix]=ismember(s.sample_id,ref.sample_id);
assert(all(found) && height(ref)==height(s));
ref=ref(ix,:);
[E,O,valid]=matched_v13_states(ref);
assert(all(valid),'部分换道样本缺少参考帧有效状态。');

cutIn=s.original_scene=="FrontCutIn";
L.neighbour_role=L.role;
L.neighbour_role(cutIn)="target_rear";
L.ego_perspective=repmat("lane_changing_vehicle",height(L),1);
L.ego_perspective(cutIn)="target_lane_follower";
L.target_offset_along_road_m=double(ref.ego_direction).*(O(:,1)-E(:,1));
L.evidence_minus_lane_crossing_s=(s.reference_tick-w.lane_switch_tick)*C.dt;
L.response_actor_ids=w.response_actor_ids;
L.lane_changer_id=double(s.ego_id);
L.lane_changer_id(cutIn)=double(s.target_id(cutIn));
L.neighbour_id=double(s.target_id);
L.neighbour_id(cutIn)=double(s.ego_id(cutIn));

fit=load(fullfile(resultRoot,"fit_parameters.mat"),'theta','native','threshold');
P=risk_lab_config();
pNative=matched_v13_params(P,fit.native);
pTuned=matched_v13_params(P,fit.theta);
horizon=max(pNative.horizon,pTuned.horizon);
G=matched_v13_geometry(O(cutIn,:),E(cutIn,:),0:C.dt:horizon,P);
flipped=L(cutIn,:);
flipped.ego_perspective(:)="lane_changing_vehicle";
flipped.target_offset_along_road_m=-flipped.target_offset_along_road_m;
[~,reversedNative]=matched_v13_sources(G,pNative);
[~,reversedTuned]=matched_v13_sources(G,pTuned);
flipped.native_score=reversedNative;
flipped.tuned_score=reversedTuned;
flipped.tuned_alarm=flipped.tuned_score>=fit.threshold(2);
L=[L;flipped];
writetable(L,fullfile(root,"lateral_reference_scores.csv"));
results=role_metrics(L,fit.threshold);
writetable(results,fullfile(root,"lateral_role_metrics.csv"));
fprintf('完成 %d 对的回放范围复核和 %d 个换道类正例的角色复核。\n',height(W)/2,nnz(lateral&S.label==1));
end

function Q=playback_summary(W,dt)
A=W(W.label==1,:);
B=W(W.label==0,:);
[found,i]=ismember(A.match_id,B.match_id);
assert(all(found) && height(A)==height(B));
B=B(i,:);
old=(A.evaluation_end_tick-A.clip_start_tick)*dt;
pos=(A.playback_end_tick-A.playback_start_tick)*dt;
ctl=(B.playback_end_tick-B.playback_start_tick)*dt;
lo=max(A.playback_start_tick-A.baseline_tick,B.playback_start_tick-B.baseline_tick);
hi=min(A.playback_end_tick-A.baseline_tick,B.playback_end_tick-B.baseline_tick);
shared=(hi-lo)*dt;
complete=isfinite(A.onset_tick)&isfinite(A.recovery_tick) & A.onset_tick>=A.playback_start_tick & ...
    A.recovery_tick<=A.playback_end_tick;
lane=A.original_scene~="CarFollowing";
contexts=["All","CarFollowing","LaneChangeFamily","LaneChange","FrontCutIn"];
rows=cell(0,1);
for task=["All","transition","evolution","recognition"]
    for ds=["All","ngsim","highd"]
        for scene=contexts
            m=(task=="All"|A.task==task)&(ds=="All"|A.dataset==ds);
            if scene=="LaneChangeFamily", m=m&lane;
            elseif scene~="All", m=m&A.original_scene==scene; end
            if ~any(m), continue, end
            row=struct('task',task,'dataset',ds,'scene',scene,'pairs',nnz(m), ...
                'old_median_s',median(old(m)),'positive_full_median_s',median(pos(m)), ...
                'control_full_median_s',median(ctl(m)),'shared_full_median_s',median(shared(m)), ...
                'positive_gained_time',nnz(m&(pos>old)), ...
                'positive_onset_and_recovery_observed',nnz(m&complete), ...
                'positive_lane_phase_observed',nnz(m&A.lane_phase_observed), ...
                'either_side_clipped_by_observation',nnz(m&(A.is_clipped_before|A.is_clipped_after| ...
                B.is_clipped_before|B.is_clipped_after)));
            rows{end+1,1}=struct2table(row); %#ok<AGROW>
        end
    end
end
Q=vertcat(rows{:});
end

function T=role_metrics(L,threshold)
Methods=["native_v13","tuned_v13","two_dimensional_TTC"];
scores=[L.native_score,L.tuned_score,L.ttc_baseline_score];
[g,split,task,role,pov]=findgroups(L.split,L.task,L.neighbour_role,L.ego_perspective);
result=cell(0,1);
for j=1:numel(split)
    for subset=["all","initial_matched","phase_matched","response_supported"]
        keep=g==j;
        if subset=="response_supported"
            withResponse=ismember(L.evidence,["response","geometry_and_response"]);
            keep=keep&ismember(L.match_id,L.match_id(keep&L.label==1&withResponse));
        elseif subset~="all"
            keep=keep&L.match_level==subset;
        end
        a=find(keep&L.label==1); b=find(keep&L.label==0);
        if isempty(a), continue, end
        [found,q]=ismember(L.match_id(a),L.match_id(b));
        assert(all(found) && numel(a)==numel(b));
        b=b(q);
        r=";"+L.response_actor_ids(a)+";";
        counts=struct('split',split(j),'task',task(j),'role',role(j),'ego_perspective',pov(j), ...
            'subset',subset,'pairs',numel(a),'n_geometry_only',nnz(L.evidence(a)=="geometry"), ...
            'n_response_only',nnz(L.evidence(a)=="response"), ...
            'n_geometry_and_response',nnz(L.evidence(a)=="geometry_and_response"), ...
            'n_lane_changer_response',nnz(arrayfun(@contains,r,";"+string(L.lane_changer_id(a))+";")), ...
            'n_other_vehicle_response',nnz(arrayfun(@contains,r,";"+string(L.neighbour_id(a))+";")), ...
            'n_positive_target_ahead_at_reference',nnz(L.target_offset_along_road_m(a)>0), ...
            'n_positive_evidence_before_crossing',nnz(L.evidence_minus_lane_crossing_s(a)<0));
        for k=1:numel(Methods)
            d=scores(a,k)-scores(b,k);
            row=counts;
            row.method=Methods(k);
            row.threshold=threshold(k);
            row.pair_win=mean(double(d>0)+.5*double(d==0));
            z=matched_v13_binary(L.label(keep),scores(keep,k),threshold(k));
            result{end+1,1}=[struct2table(row),struct2table(z)]; %#ok<AGROW>
        end
    end
end
T=vertcat(result{:});
end
