function R=run_original_paired_validation(overrides)
% 进入原全量归档验证；将执行原流程中的训练站点标定，耗时与外部数据有关。
root=startup_urgent_project();L=jsondecode(fileread(fullfile(root,'local_paths.json')));
assert(isfolder(L.archiveRoot),'请先在local_paths.json中指定已有validation_samples目录。');
if nargin<1,overrides=struct();end
oldPath=path;clean=onCleanup(@()path(oldPath));
addpath(fullfile(root,'original_validation'),'-begin');
addpath(fullfile(root,'original_validation','matched_sample_validation'),'-begin');
C=matched_v13_config();C.dataRoot=L.archiveRoot;
C.outputBase=fullfile(root,'outputs','original_recalibration');
fields=fieldnames(overrides);for j=1:numel(fields),C.(fields{j})=overrides.(fields{j});end
R=run_matched_v13_validation(C);
end
