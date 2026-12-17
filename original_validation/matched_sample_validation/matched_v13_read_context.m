function F = matched_v13_read_context(archive,S,W,C)
% 回放字段与原评估片段同源。缓存最近一段录制，连续浏览无需重新解码。
persistent cache
state=["x_causal","y_causal","vx_causal","vy_causal","heading_causal","length","width"];
properties=[state,"causal_ready","direction","lane"];
geometry=["active_phase","longitudinal_gap_m","signed_body_margin_m"];
clips=cell(height(S),1);
assert(isequal(S.sample_id,W.sample_id));
for k=1:height(S)
    path=fullfile(archive,S.source_trajectory_file(k));
    pairPath=fullfile(archive,S.source_pair_file(k));
    if isempty(cache) || cache.path~=path || cache.pairPath~=pairPath
        V=parquetread(path,'SelectedVariableNames',cellstr(["id","tick",properties]));
        P=parquetread(pairPath,'SelectedVariableNames',cellstr(["interaction_id","tick",geometry]));
        cache=struct('path',path,'pairPath',pairPath,'vehicles',V,'pairs',P);
    end
    tick=(W.playback_start_tick(k):W.playback_end_tick(k)).';
    G=cache.pairs;
    hit=double(G.interaction_id)==S.interaction_id(k)&G.tick>=tick(1)&G.tick<=tick(end);
    G=sortrows(G(hit,:),'tick');
    assert(isequal(double(G.tick),tick),'原车对观测存在未登记的断帧。');
    V=cache.vehicles;
    A=vehicle_rows(V,S.ego_id(k),tick,properties,"ego_");
    B=vehicle_rows(V,S.target_id(k),tick,properties,"target_");
    times=table(repmat(S.sample_id(k),numel(tick),1),tick, ...
        (tick-S.baseline_tick(k))*C.dt,(tick-S.reference_tick(k))*C.dt, ...
        'VariableNames',{'sample_id','tick','time_from_baseline_s','time_from_reference_s'});
    clips{k}=[times,A,B,G(:,cellstr(geometry))];
end
F=vertcat(clips{:});
end

function P=vehicle_rows(V,id,tick,properties,prefix)
hit=double(V.id)==id & V.tick>=tick(1) & V.tick<=tick(end);
U=sortrows(V(hit,:),'tick');
assert(isequal(double(U.tick),tick),'车辆轨迹与车对时间不一致。');
P=U(:,cellstr(properties));
P.Properties.VariableNames=cellstr(prefix+properties);
end
