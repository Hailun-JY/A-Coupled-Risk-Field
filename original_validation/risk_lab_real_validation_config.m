function C = risk_lab_real_validation_config(profile)
% Configure data sources and evaluation. Model parameters come from risk_lab_config.
if nargin == 0, profile = "full"; end
C.protocolVersion = "v13_corrected_1";
C.inputRoot = 'F:\datasets\ndd_pipeline\processed\ift_interaction_events_v2_cifix';
C.tracksRoot = 'F:\datasets\ndd_pipeline\processed\standardized_tracks';
C.indexFile = fullfile(C.inputRoot,'event_index_all.csv');
C.ngsimRawRoot = 'E:\博\NGSIM数据1';
C.highdRawRoot = 'F:\datasets\ndd_pipeline\HighD';
C.ngsimSource = "official_txt";  % Also: standardized_ngsim, model_csv
C.highdSource = "official_tracks";  % Also: standardized_highd, model_csv
C.highdMetaRoot = C.highdRawRoot;
C.requireClockMatch = true;  % In raw mode match frame ID and clock against index source.
C.lateralFitWindow_s = 0.60;
C.maxLateralSpeed_mps = 4.0;
C.maxTrajectoryStep_s = 0.15;
C.eventStrength = "strict";  % Use "all" for a distinct sensitivity run.
C.eventIDs = strings(0,1);  % Optional exact event IDs for a diagnostic run.
C.laneFile = '';  % Optional bounds in model y: HighD y or NGSIM -Local_X in m.
C.edgeFile = '';  % Supply verified drivable edges in the same coordinates.
C.outputRoot = fullfile(fileparts(mfilename('fullpath')),'outputs','real_validation_corrected',char(profile));
C.usePastLaneProxy = true;  % Local lane geometry estimated strictly before the anchor.
C.laneHistory_s = 45;
C.laneHistoryRadius_m = 110;
C.laneMinVehicles = 5;
C.laneWidthRange_m = [2.6 4.5];
C.seed = 271126;
C.anchorOffset_s = -0.60;
C.syncTolerance_s = 0.055;
C.maxAnchorAge_s = 0.13;
C.historyForBrake_s = 0.50;
C.labelDelay_s = 0.25;
C.responseHorizon_s = 2.60;  % Keep label window fixed if the candidate horizon changes.
C.brakeThreshold_mps2 = -0.50;  % Common sustained deceleration endpoint.
C.hardBrakeThreshold_mps2 = -2.50;  % Report severe response separately.
C.brakeHold_s = 0.30;
C.geomThreshold_m = 1;
C.minCoverage = 0.85;
C.validationFPR = 0.10;
C.guard_s = 18;
C.minRecordingSplit = 5;
C.bootstrap = 250;
C.saveSampleCache = false;  % Per-event scores, source time series summaries and gaps are CSV.
C.savePathCSV = false;  % Full per-action time series export can be large.
switch string(profile)
    case "smoke"
        C.maxNGSIM = 120; C.maxHighD = 120; C.bootstrap = 0;
    case "pilot"
        C.maxNGSIM = 1800; C.maxHighD = 1200;
    case "full"
        C.maxNGSIM = 0; C.maxHighD = 0;
    otherwise
        error('Use smoke, pilot or full.');
end
end
