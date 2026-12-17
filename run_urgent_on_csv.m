function [F,S]=run_urgent_on_csv(trackFile,pairFile,outputDir,qualityPolicy)
% 对统一格式的新数据评分；不根据模型分数生成正负标签，也不自动重新标定。
root=startup_urgent_project();C=ui_config();
if nargin<3||isempty(outputDir),outputDir=fullfile(root,'outputs','new_data');end
if nargin>=4,C.qualityPolicy=qualityPolicy;end
[T,I]=ui_load_data(trackFile,pairFile);[F,S]=ui_score_catalog(T,I,C);
if ~isfolder(outputDir),mkdir(outputDir);end
writetable(F,fullfile(outputDir,'frame_scores.csv'),'Encoding','UTF-8');
writetable(S,fullfile(outputDir,'reference_scores.csv'),'Encoding','UTF-8');
save(fullfile(outputDir,'scored_data.mat'),'C','I','S','F');
fprintf('完成%d个车对片段、%d个同步时刻；未知标签继续保留为NaN。\n',height(S),height(F));
end
