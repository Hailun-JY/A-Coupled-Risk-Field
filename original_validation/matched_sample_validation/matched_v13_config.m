function C = matched_v13_config()
% 配对轨迹验证的路径、样本规模和参数搜索口径。
here = fileparts(mfilename('fullpath'));
C.modelRoot = fileparts(here);
C.dataRoot = fullfile("F:\datasets\ndd_pipeline\processed\urgent_vehicle_interactions", ...
    "validation_samples_20261201T043323Z");
C.outputBase = fullfile(C.modelRoot, "outputs", "matched_v13");
C.highdToolRoot = "F:\datasets\highD-dataset-visualization Matlab";
C.highdMetaRoot = "F:\datasets\ndd_pipeline\HighD";
% Cover the original body extents across the 60 archived HighD recordings.
C.highdXLim = [-25 440];
C.seed = 20261201;
C.tasks = ["transition","evolution","recognition"];
% 三行依次为转变、演化和阶段识别，两列为每个 NGSIM 站点及 HighD 的跟车配对数。
C.followQuotas = [200 75; 200 75; 300 250];
C.fitSite = "I-80";
C.testSite = "US-101";
C.dt = 0.1;
C.playbackContext_s = 1.0;
C.horizons_s = [0 1.2 2.0 2.6 3.4];
C.batchFrames = 6000;
C.saveTimeSeries = true;
C.saveFigure = true;
end
