function [F,S]=run_urgent_demo(makePlots)
% 一键复现三类真实紧迫段与普通对照；不需要外部原始数据。
if nargin<1,makePlots=true;end
root=startup_urgent_project();C=ui_config();
[T,I]=ui_load_data(fullfile(root,'data','demo_tracks.csv'),fullfile(root,'data','demo_pairs.csv'));
[F,S]=ui_score_catalog(T,I,C);
if ~isfolder(C.outputDir),mkdir(C.outputDir);end
writetable(F,fullfile(C.outputDir,'frame_scores.csv'),'Encoding','UTF-8');
writetable(S,fullfile(C.outputDir,'reference_scores.csv'),'Encoding','UTF-8');
save(fullfile(C.outputDir,'demo_results.mat'),'C','S','F');
if makePlots
    f=figure('Visible','off','Color','w','Position',[100 100 1120 680]);
    scenes=unique(I.scene,'stable');tiledlayout(numel(scenes),1,'TileSpacing','compact');
    for j=1:numel(scenes)
        ax=nexttile;hold(ax,'on');use=I(I.scene==scenes(j),:);
        for k=1:height(use)
            q=F(F.pair_id==use.pair_id(k),:);style='-';color=[.8 .25 .12];
            if use.label(k)==0,style='--';color=[.15 .4 .65];end
            plot(ax,q.time_s,q.model_score,style,'Color',color,'LineWidth',1.5,'DisplayName',use.pair_id(k));
        end
        yline(ax,C.threshold,':','DisplayName','Frozen I-80 threshold');ylim(ax,[0 1.02]);grid(ax,'on');
        title(ax,scenes(j),'Interpreter','none');ylabel(ax,'Score');xlabel(ax,'Time from baseline (s)');legend(ax,'Interpreter','none');
    end
    exportgraphics(f,fullfile(C.outputDir,'three_real_pairs.png'),'Resolution',220);
    exportgraphics(f,fullfile(C.outputDir,'three_real_pairs.pdf'),'ContentType','vector');
    savefig(f,fullfile(C.outputDir,'three_real_pairs.fig'));close(f);
end
disp(S(:,{'pair_id','reference_score','label','reverse_flagged_frames'}));
fprintf('演示输出：%s\n',C.outputDir);
end
