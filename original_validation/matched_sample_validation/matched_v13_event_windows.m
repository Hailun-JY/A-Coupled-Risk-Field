function W = matched_v13_event_windows(archive,S,C)
% 以原车对的连续观测为界，为两侧补齐可见的换道动作和紧迫演化。
W=S(:,{'match_id','sample_id','dataset','recording','site','task','original_scene', ...
    'role','match_level','label','interaction_id','maneuver_id','event_id','baseline_tick', ...
    'clip_start_tick','reference_tick','evaluation_end_tick','lane_switch_tick', ...
    'onset_tick','first_response_tick','recovery_tick','evidence'});
W.response_actor_ids=strings(height(W),1);
if isempty(W), return, end
names=["pair_first_tick","pair_last_tick","phase_first_tick","phase_last_tick","source_lane","target_lane", ...
    "contraction_window_start_tick","min_observed_margin_tick","last_evaluated_tick"];
for name=names, W.(name)=nan(height(W),1); end
[group,dataset,recording]=findgroups(W.dataset,W.recording);
for k=1:numel(dataset)
    ii=find(group==k);
    folder=fullfile(archive,"recordings",dataset(k),recording(k));
    [index,move,ev]=source_index(folder);
    [found,q]=ismember(W.interaction_id(ii),index.interaction_id);
    assert(all(found),'原始录制中找不到车对编号 %s。',recording(k));
    W.pair_first_tick(ii)=index.first_tick(q);
    W.pair_last_tick(ii)=index.last_tick(q);

    hasManeuver=ii(W.maneuver_id(ii)>0);
    if ~isempty(hasManeuver)
        [found,q]=ismember(W.maneuver_id(hasManeuver),move.maneuver_id);
        assert(all(found),'原始录制中找不到换道动作编号 %s。',recording(k));
        W.lane_switch_tick(hasManeuver)=move.lane_switch_tick(q);
        W.phase_first_tick(hasManeuver)=move.phase_first_tick(q);
        W.phase_last_tick(hasManeuver)=move.phase_last_tick(q);
        W.source_lane(hasManeuver)=move.source_lane(q);
        W.target_lane(hasManeuver)=move.target_lane(q);
    end

    positives=ii(W.label(ii)==1);
    if ~isempty(positives)
        [found,q]=ismember(W.event_id(positives),ev.event_id);
        assert(all(found) && isequal(W.interaction_id(positives),ev.interaction_id(q)), ...
            '紧迫事件与对应车对的索引不一致。');
        W.contraction_window_start_tick(positives)=ev.contraction_window_start_tick(q);
        W.min_observed_margin_tick(positives)=ev.min_observed_margin_tick(q);
        W.last_evaluated_tick(positives)=ev.last_evaluated_tick(q);
        W.response_actor_ids(positives)=fillmissing(ev.response_actor_ids(q),'constant',"");
    end
end

pad=round(C.playbackContext_s/C.dt);
first=min([W.clip_start_tick,W.phase_first_tick,W.lane_switch_tick,W.contraction_window_start_tick],[],2,'omitnan');
last=max([W.evaluation_end_tick,W.phase_last_tick,W.lane_switch_tick,W.recovery_tick, ...
    W.min_observed_margin_tick,W.last_evaluated_tick],[],2,'omitnan');
% 以各自基准帧对齐，为配对两侧申请同一段相对时间。
group=findgroups(W.match_id);
left=splitapply(@min,first-W.baseline_tick,group);
right=splitapply(@max,last-W.baseline_tick,group);
W.requested_start_tick=W.baseline_tick+left(group)-pad;
W.requested_end_tick=W.baseline_tick+right(group)+pad;
W.playback_start_tick=max(W.pair_first_tick,W.requested_start_tick);
W.playback_end_tick=min(W.pair_last_tick,W.requested_end_tick);
assert(all(W.playback_start_tick<=W.clip_start_tick & W.playback_end_tick>=W.evaluation_end_tick), ...
    '原档案的观测范围与既有评估片段不一致。');
W.is_clipped_before=W.playback_start_tick>W.requested_start_tick;
W.is_clipped_after=W.playback_end_tick<W.requested_end_tick;
W.lane_phase_observed=isfinite(W.phase_first_tick)&isfinite(W.phase_last_tick) & ...
    W.phase_first_tick>=W.playback_start_tick & W.phase_last_tick<=W.playback_end_tick;
end

function [index,move,ev]=source_index(folder)
persistent cache
if isempty(cache) || cache.folder~=folder
    index=read_columns(folder,"interaction_index.csv",["interaction_id","first_tick","last_tick"]);
    move=read_columns(folder,"maneuvers.csv",["maneuver_id","lane_switch_tick","phase_first_tick", ...
        "phase_last_tick","source_lane","target_lane"]);
    ev=read_columns(folder,"urgent_events.csv",["event_id","interaction_id", ...
        "contraction_window_start_tick","min_observed_margin_tick","last_evaluated_tick","response_actor_ids"]);
    cache=struct('folder',folder,'index',index,'move',move,'ev',ev);
else
    index=cache.index; move=cache.move; ev=cache.ev;
end
end

function T=read_columns(folder,name,columns)
file=fullfile(folder,name);
opt=detectImportOptions(file,'TextType','string','Encoding','UTF-8');
opt.SelectedVariableNames=cellstr(columns);
numeric=setdiff(columns,"response_actor_ids");
opt=setvartype(opt,cellstr(numeric),'double');
if ismember("response_actor_ids",columns), opt=setvartype(opt,'response_actor_ids','string'); end
T=readtable(file,opt);
end
