function V=ui_pair_rows(T,I)
% 仅连接实际同步观测；同一标准表可用于自然驾驶或自动驾驶车对。
assert(height(I)==1,'一次传入一个车对索引。');
within=T.recording_id==I.recording_id & T.time_s>=I.start_s-1e-7 & T.time_s<=I.end_s+1e-7;
cols={'time_s','x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m','ready'};
E=T(within & T.track_id==I.ego_id,cols);O=T(within & T.track_id==I.target_id,cols);
E.key=round(E.time_s*1e6);O.key=round(O.time_s*1e6); % 微秒键避免浮点写出误差。
E.Properties.VariableNames(1:end-1)=strcat('ego_',E.Properties.VariableNames(1:end-1));
O.Properties.VariableNames(1:end-1)=strcat('target_',O.Properties.VariableNames(1:end-1));
V=sortrows(innerjoin(E,O,'Keys','key'),'key');
assert(all(abs(V.ego_time_s-V.target_time_s)<1e-6),'两车时间不一致。');
V.time_s=V.ego_time_s;
end
