function result = matched_v13_reports(T,M,F,values,S,cut,root,C)
% 同一参考帧上比较原始 V13、标定 V13 与二维 TTC。
model=["native_v13","tuned_v13","two_dimensional_TTC"];
Z=[T.native_score T.tuned_score T.ttc_baseline_score];
group=T.split;
cases=M(:,{'match_id','task','split','dataset','recording','site','main_scene', ...
    'original_scene','role','match_level'});
[fa,pa]=ismember(M.positive_sample_id,T.sample_id);
[fb,pb]=ismember(M.ordinary_sample_id,T.sample_id);
assert(all(fa & fb));
cases.case_evidence=T.evidence(pa);
out=cell(0,1); PR=cell(0,1);
for k=1:numel(model)
    wins=double(Z(pa,k)>Z(pb,k))+.5*double(Z(pa,k)==Z(pb,k));
    cases.("win_"+model(k))=wins;
    cases.("score_gap_"+model(k))=Z(pa,k)-Z(pb,k);
end
for split=["I80_fit","US101_holdout","HighD_supplement"]
    for task=C.tasks
        for scene=["All","CarFollowing","LaneChangeFamily","LaneChange","FrontCutIn"]
            for mode=["all","initial_matched","phase_matched","response_only"]
                use=cases.split==split & cases.task==task;
                if scene=="LaneChangeFamily", use=use&cases.main_scene=="LaneChange";
                elseif scene~="All", use=use&cases.original_scene==scene; end
                if mode=="response_only", use=use&cases.case_evidence=="response";
                elseif mode~="all", use=use&cases.match_level==mode; end
                if ~any(use), continue; end
                ii=[pa(use);pb(use)];
                assert(all(group(ii)==split));
                for k=1:numel(model)
                    [z,curve]=matched_v13_binary(T.label(ii),Z(ii,k),cut(k));
                    wins=cases.("win_"+model(k));
                    row=struct('split',split,'task',task,'scene',scene,'subset',mode, ...
                        'method',model(k),'pairs',nnz(use),'threshold',cut(k), ...
                        'pair_win',mean(wins(use)));
                    out{end+1,1}=[struct2table(row),struct2table(z)]; %#ok<AGROW>
                    if scene=="All" && mode=="initial_matched" && split~="I80_fit"
                        curve.split=repmat(split,height(curve),1);
                        curve.task=repmat(task,height(curve),1);
                        curve.method=repmat(model(k),height(curve),1);
                        PR{end+1,1}=curve; %#ok<AGROW>
                    end
                end
            end
        end
    end
end
result=vertcat(out{:});
writetable(result,fullfile(root,"recognition_metrics.csv"));
writetable(cases,fullfile(root,"paired_score_differences.csv"));
if ~isempty(PR), writetable(vertcat(PR{:}),fullfile(root,"precision_recall_curves.csv")); end
shape=trajectory_stats(S,F,values(:,2),cut(2),C.dt);
writetable(shape,fullfile(root,"trajectory_metrics.csv"));
writetable(shape_summary(shape),fullfile(root,"trajectory_summary.csv"));
if C.saveFigure, comparison_figure(result,root,C.tasks); end
end

function S=trajectory_stats(S,F,score,threshold,dt)
S=S(:,{'sample_id','match_id','task','dataset','recording','site','split', ...
    'main_scene','original_scene','match_level','label','baseline_tick','reference_tick','onset_tick','recovery_tick'});
n=height(S);
endpoints=nan(n,8);
edges=[0;cumsum(accumarray(F.sample_row,1,[n,1],@sum,0))];
for i=1:n
    rows=edges(i)+1:edges(i+1);
    assert(all(F.sample_row(rows)==i));
    tick=double(F.tick(rows));
    use=tick>=S.baseline_tick(i);
    rows=rows(use);
    tick=tick(use);
    z=score(rows);
    keep=isfinite(z);
    if ~any(keep), continue; end
    k=find(tick==S.baseline_tick(i),1);
    ri=find(tick==S.recovery_tick(i),1);
    ti=find(tick==S.onset_tick(i),1);
    j=find(z>=threshold,1);
    [peak,p]=max(z,[],'omitnan');
    endpoints(i,1:3)=[z(k),peak,tick(p)];
    if ~isempty(ti), endpoints(i,4)=z(ti); end
    if ~isempty(ri), endpoints(i,5)=z(ri); end
    if ~isempty(j)
        endpoints(i,6)=tick(j);
        endpoints(i,7)=(tick(j)-S.onset_tick(i))*dt;
    end
    endpoints(i,8)=peak-z(k);
end
S=[S,array2table(endpoints,'VariableNames',{'baseline_score','peak_score','peak_tick','score_at_onset', ...
    'score_at_recovery','first_alarm_tick','first_alarm_minus_onset_s','risk_rise'})];
S.risk_relief=S.peak_score-S.score_at_recovery;
end

function K=shape_summary(S)
[g,split,task,scene,label]=findgroups(S.split,S.task,S.main_scene,S.label);
n=splitapply(@numel,S.peak_score,g);
rise=splitapply(@(x)median(x,'omitnan'),S.risk_rise,g);
relief=splitapply(@(x)median(x,'omitnan'),S.risk_relief,g);
timed=splitapply(@(x)sum(isfinite(x)),S.first_alarm_minus_onset_s,g);
offset=splitapply(@(x)median(x,'omitnan'),S.first_alarm_minus_onset_s,g);
f=splitapply(@(x)mean(isfinite(x)),S.first_alarm_tick,g);
K=table(split,task,scene,label,n,rise,relief,timed,offset,f,'VariableNames', ...
    {'split','task','main_scene','label','samples','median_risk_rise','median_risk_relief', ...
    'n_timed_alarms','median_first_alarm_minus_onset_s','fraction_any_alarm_in_window'});
end

function comparison_figure(M,root,tasks)
fig=figure('Visible','off','Color','w','Position',[40 40 1320 520]);
clean=onCleanup(@()close(fig));
tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
domains=["US101_holdout","HighD_supplement"];
labels={'由稳转紧','起点至缓解','阶段识别'};
domainTitle=["US-101 站点留出","HighD 补充验证"];
methods=["native_v13","tuned_v13","two_dimensional_TTC"];
for d=1:2
    ax=nexttile();
    x=nan(numel(tasks),3);
    for i=1:numel(tasks)
        for j=1:3
            q=M(M.split==domains(d)&M.task==tasks(i)&M.scene=="All" ...
                &M.subset=="initial_matched"&M.method==methods(j),:);
            if ~isempty(q), x(i,j)=q.AP; end
        end
    end
    b=bar(ax,x,'grouped','EdgeColor','none');
    colors=[.36 .48 .60;.05 .46 .43;.67 .40 .21];
    for i=1:3, b(i).FaceColor=colors(i,:); end
    yline(ax,.5,':','Color',[.50 .52 .56],'HandleVisibility','off');
    title(ax,domainTitle(d),'Interpreter','none');
    set(ax,'FontName','Microsoft YaHei','XTick',1:numel(tasks),'XTickLabel',labels);
    ylim(ax,[0,1.04]); ylabel(ax,'AP');
    legend(ax,{'原版 V13','标定 V13','二维 TTC'},'Location','southoutside', ...
        'Orientation','horizontal','Box','off');
    grid(ax,'on'); box(ax,'off');
end
exportgraphics(fig,fullfile(root,"score_comparison.png"),'Resolution',175);
savefig(fig,fullfile(root,"score_comparison.fig"));
end
