function varargout=run_urgent_real_fields(mode,caseId)
% 原三类真实案例的四场分解、总览与交互播放器。
if nargin<1,mode='overview';end
if nargin<2,caseId='US101_CF';end
root=startup_urgent_project();addpath(fullfile(root,'real_demo'),'-begin');
C=demo_v13_real_event_fields('config');C.caseId=caseId;
C.outputDir=fullfile(root,'outputs','real_fields');
[varargout{1:nargout}]=demo_v13_real_event_fields(mode,C);
end
