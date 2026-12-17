function I=build_v13_real_event_cache(C)
% BUILD_V13_REAL_EVENT_CACHE  复用原配对索引，只读取被选中案例的轨迹。
% 不扫描原始事件，不重新提取紧急候选，不调参，不按风险得分筛选案例。
% 每个NGSIM站点及HighD各事件类型至多一例：evolution > transition > recognition。
% 同层内选初始纵向净距、接近速度、窗口时长最接近组内中位数的案例。
% 可用性只检查同步因果状态和已标注阶段；前六个候选逐一尝试并留审计。

assert(strlength(string(C.resultRoot))>0&&strlength(string(C.dataRoot))>0, ...
    '请设置C.resultRoot和C.dataRoot；前者为验证结果，后者为原配对轨迹目录。');
path=fullfile(C.resultRoot,'selected_samples.csv');
assert(isfile(path),'找不到selected_samples.csv：%s',path);
io=detectImportOptions(path,'TextType','string');
io=setvartype(io,{'recording','sample_id','match_id','trace_file','dataset','site', ...
    'original_scene','task','match_level','role'},'string');
S=readtable(path,io);
Q=S(S.label==1&S.match_level=="initial_matched",:);
assert(~isempty(Q),'索引中没有initial_matched正例。');
if ~exist(C.cacheDir,'dir'), mkdir(C.cacheDir); end
groups={"US-101","I-80","HighD"}; scenes={"CarFollowing","LaneChange","FrontCutIn"};
codes={'CF','LC','CI'}; priorities=["evolution","transition","recognition"];
entries={}; audit={}; attempts={};
for g=1:numel(groups)
    group=groups{g};
    if group=="HighD", inGroup=Q.dataset=="highd";
    else, inGroup=Q.dataset=="ngsim"&Q.site==group; end
    for h=1:numel(scenes)
        scene=scenes{h}; pool=Q(inGroup&Q.original_scene==scene,:);
        chosen=[]; selectedFrames=table(); chosenTask=""; note="没有合适的同步状态";
        counts=arrayfun(@(j)nnz(pool.task==priorities(j)),1:3);
        for p=1:3
            if ~isempty(chosen), break; end
            candidates=pool(pool.task==priorities(p),:);
            if p==1
                candidates=candidates(isfinite(candidates.onset_tick)&isfinite(candidates.recovery_tick),:);
            elseif p==2
                candidates=candidates(isfinite(candidates.onset_tick),:);
            end
            if isempty(candidates), continue; end
            X=[double(candidates.initial_longitudinal_gap_m), ...
                double(candidates.initial_longitudinal_closing_mps), ...
                .1*double(candidates.evaluation_end_tick-candidates.baseline_tick)];
            med=median(X,1,'omitnan'); scale=median(abs(X-med),1,'omitnan');
            scale=max(scale,[1,.25,.5]);
            distance=sum(abs(X-med)./scale,2); distance(~isfinite(distance))=Inf;
            candidates.display_distance=distance;
            candidates=sortrows(candidates,{'display_distance','match_id'});
            for k=1:min(6,height(candidates))
                z=candidates(k,:); pair=S(S.match_id==z.match_id,:);
                try
                    assert(height(pair)==2&&all(sort(pair.label)==[0;1]),'配对索引不完整。');
                    F=matched_v13_read_frames(C.dataRoot,S,pair);
                    F=attach_metadata(F,pair);
                    P=F(F.label==1,:);
                    keys=[z.baseline_tick,z.reference_tick];
                    if p<=2, keys=[keys,z.onset_tick]; end
                    if p==1, keys=[keys,z.recovery_tick]; end
                    ready=logical(P.ego_causal_ready)&logical(P.target_causal_ready);
                    vars=["x_causal","y_causal","vx_causal","vy_causal","heading_causal","length","width"];
                    ready=ready&all(isfinite(double(P{:,"ego_"+vars})),2)& ...
                        all(isfinite(double(P{:,"target_"+vars})),2);
                    assert(all(ismember(keys,P.tick(ready))),'标注阶段没有同步可用的因果状态。');
                    expected=(double(z.baseline_tick):double(z.evaluation_end_tick)).';
                    observed=sort(double(P.tick(ready&P.tick>=z.baseline_tick&P.tick<=z.evaluation_end_tick)));
                    assert(isequal(observed,expected),'比较窗内同步状态有缺口，不补成完整过程。');
                    chosen=z; selectedFrames=F; chosenTask=priorities(p); note="已按索引读取";
                    attempts(end+1,:)={group,scene,z.match_id,priorities(p),"selected",""}; %#ok<AGROW>
                    break;
                catch err
                    attempts(end+1,:)={group,scene,z.match_id,priorities(p),"unavailable",string(err.message)}; %#ok<AGROW>
                end
            end
        end
        if isempty(chosen)
            audit(end+1,:)={group,scene,counts(1),counts(2),counts(3),"","",note}; %#ok<AGROW>
            continue;
        end
        cohort=replace(group,{'US-101','I-80'},{'US101','I80'});
        caseId=cohort+"_"+codes{h}; file=caseId+".csv";
        writetable(selectedFrames,fullfile(C.cacheDir,file));
        entries(end+1,:)={caseId,chosen.dataset,chosen.site,chosen.recording,scene,chosen.role, ...
            chosenTask,chosen.match_id,file,"metadata_medoid_no_score_selection",true}; %#ok<AGROW>
        audit(end+1,:)={group,scene,counts(1),counts(2),counts(3),chosenTask,chosen.match_id,note}; %#ok<AGROW>
    end
end
names={'case_id','dataset','site','recording','scene','role','task','match_id','file','selection','available_states'};
if isempty(entries), I=cell2table(cell(0,numel(names)),'VariableNames',names);
else, I=cell2table(entries,'VariableNames',names); end
writetable(I,fullfile(C.cacheDir,'case_index.csv'));
frozen=fullfile(C.sourceDir,'frozen_parameters.csv');
if isfile(frozen), copyfile(frozen,fullfile(C.cacheDir,'frozen_parameters.csv')); end
% 仅在选例完成后连接既有得分，作为复算校核，不参与选例排序。
scoreFile=fullfile(C.resultRoot,'risk_time_series.csv');
if isfile(scoreFile)&&height(I)>0
    so=detectImportOptions(scoreFile,'TextType','string');
    so.SelectedVariableNames={'sample_id','tick','tuned_score'};
    so=setvartype(so,'sample_id','string'); R=readtable(scoreFile,so);
    keys=string(R.sample_id)+"/"+string(R.tick);
    for j=1:height(I)
        file=fullfile(C.cacheDir,string(I.file(j))); F=readtable(file,'TextType','string');
        [ok,ix]=ismember(string(F.sample_id)+"/"+string(F.tick),keys);
        F.tuned_score=nan(height(F),1); F.tuned_score(ok)=R.tuned_score(ix(ok));
        writetable(F,file);
    end
end
writetable(cell2table(audit,'VariableNames',{'cohort','scene','n_evolution','n_transition','n_recognition', ...
    'selected_task','selected_match_id','status'}),fullfile(C.cacheDir,'coverage_audit.csv'));
if ~isempty(attempts)
    writetable(cell2table(attempts,'VariableNames',{'cohort','scene','match_id','task','status','reason'}), ...
        fullfile(C.cacheDir,'candidate_attempt_audit.csv'));
end
fprintf('已创建%d个真实案例缓存：%s\n',height(I),C.cacheDir);
fprintf('仅按原索引读取选中轨迹；请检查coverage_audit.csv中的缺项与阶段范围。\n');
end

function F=attach_metadata(F,S)
parts=cell(height(S),1);
numeric={'label','baseline_tick','reference_tick','onset_tick','recovery_tick','evaluation_end_tick'};
textual={'match_id','original_scene','role','dataset','site','recording','task'};
for k=1:height(S)
    T=F(string(F.sample_id)==S.sample_id(k),:);
    for j=1:numel(numeric)
        key=numeric{j}; T.(key)=repmat(double(S.(key)(k)),height(T),1);
    end
    for j=1:numel(textual)
        key=textual{j}; T.(key)=repmat(string(S.(key)(k)),height(T),1);
    end
    parts{k}=T;
end
F=vertcat(parts{:}); F=sortrows(F,{'label','tick'});
end
