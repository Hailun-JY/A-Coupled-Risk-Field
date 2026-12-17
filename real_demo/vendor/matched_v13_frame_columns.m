function columns = matched_v13_frame_columns()
% 预测模型使用单向重构状态。实测参考量只作图和验证对齐。
suffix=["x_causal","y_causal","vx_causal","vy_causal","heading_causal","length","width"];
columns=["sample_id","tick","time_from_baseline_s","time_from_reference_s", ...
    "ego_"+suffix,"target_"+suffix,"ego_causal_ready","target_causal_ready", ...
    "ego_direction","ego_lane","target_lane","longitudinal_gap_m","signed_body_margin_m","active_phase"];
end
