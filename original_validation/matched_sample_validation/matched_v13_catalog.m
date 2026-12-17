function [M,S,lanes,archive] = matched_v13_catalog(root)
% 读配对关系、样本及原始录制的车道中心。
M=read_index(fullfile(root,"matched_pairs.csv"));
S=read_index(fullfile(root,"samples.csv"));
if nargout>=3
    f=fullfile(root,"study_manifest.json");
    spec=jsondecode(fileread(f));
    archive=string(spec.source_archive);
    name=fullfile(archive,"lane_centres.csv");
    lanes=table();
    if isfile(name), lanes=read_index(name); end
end
end

function T=read_index(path)
opt=detectImportOptions(path,'Encoding','UTF-8','TextType','string');
force=["match_id","sample_id","positive_sample_id","ordinary_sample_id", ...
    "task","dataset","recording","site","main_scene","original_scene","role","match_level", ...
    "evidence","maneuver_group","vehicle_pair_group","trace_file"];
names=intersect(string(opt.VariableNames),force,'stable');
opt=setvartype(opt,cellstr(names),'string');
cols=string(opt.VariableNames);
numeric=cols(endsWith(cols,"_tick") | ismember(cols,["interaction_id","event_id","maneuver_id","ego_id","target_id"]));
if ~isempty(numeric), opt=setvartype(opt,cellstr(numeric),'double'); end
T=readtable(path,opt);
end
