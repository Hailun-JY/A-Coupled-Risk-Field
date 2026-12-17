function C=ui_config()
% 冻结的I-80参数与新数据接入选项；车辆响应不作为评分必需输入。
C.root=fileparts(mfilename('fullpath'));
C.threshold=.730756018007827;
C.theta=[3.4 2 4.5 2.5 .5 .9 30 3 14 1.4];
C.qualityPolicy='flag'; % flag复现原结果；exclude_reverse将反向速度估计帧置为缺失。
C.maxGap_s=.15;        % 10 Hz档案的缺口界限，新数据须按其采样间隔明确修改。
C.geometryHorizon_s=4.2; C.trend_s=.5; C.confirmFrames=3;
C.outputDir=fullfile(C.root,'outputs','demo');
end
