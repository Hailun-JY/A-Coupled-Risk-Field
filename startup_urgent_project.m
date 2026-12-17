function root=startup_urgent_project()
% 只加入本工具包的当前内核；历史验证版本按需单独启用。
root=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'core'),fullfile(root,'core','vendor_v13'),fullfile(root,'tests'),'-begin');
assert(startsWith(which('matched_v13_sources'),fullfile(root,'core')),'风险内核路径被其他工程覆盖。');
end
