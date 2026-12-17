function ok = risk_lab_regression_selftest()
% RISK_LAB_REGRESSION_SELFTEST  v11回归检查：三窗口、空间风险、逐帧曲线。
% 该程序不修改任何数值内核，只检查MATLAB原生GUI图形更新逻辑。
% 使用：ok=risk_lab_regression_selftest();
% 测试完成保留三个Figure，便于直接检查和交互。

% 1. 验证默认入口真正返回CF、CI和LC三个可见图窗。
R=run_risk_lab();
assert(numel(R)==3,'run_risk_lab()应返回三个受控场景播放器。');
expected={'CF','CI','LC'};
for i=1:3
    assert(strcmp(R(i).scene,expected{i}), ...
        '场景启动顺序错误：期望CF、CI、LC。');
    f=R(i).figure;
    assert(isgraphics(f,'figure'),'第%d个Figure未打开。',i);
    st=guidata(f);
    assert(isfield(st,'graphics'),'播放器缺少图形句柄集合。');
    assert(st.P.plot.fastRenderer, ...
        '第%d个场景快速绘图被回退；检查命令窗口中的警告。',i);
    assert(isfield(st.graphics,'curves'),'缺少曲线图形句柄集合。');

    % 2. 验证风险图有真实的空间数值而不是空白/全零图。
    hm=findall(st.axField,'Tag','RiskLab_FastRiskSurface');
    assert(numel(hm)==1,'第%d个场景缺少快速风险场图形对象。',i);
    % v12：图形对象必须是真正的二维image，不能再用共面的surface。
    assert(strcmp(get(hm,'Type'),'image'), ...
        '第%d个场景仍在使用旧surface风险绘图对象。',i);
    C=get(hm,'CData');
    alpha=get(hm,'AlphaData');
    valid=isfinite(C)&isfinite(alpha)&alpha>0.5;
    assert(any(valid(:)) && max(C(valid))>0.05, ...
        '第%d个场景风险场无有效可见的非零风险数据。',i);
    assert(strcmp(get(hm,'Visible'),'on') && ...
        strcmp(get(hm,'CDataMapping'),'scaled'), ...
        '第%d个场景风险图隐藏或没有使用固定[0,1]色标。',i);
    assert(max(abs(st.axField.CLim-[0 1]))<1e-12, ...
        '风险场色标应固定为[0,1]。');

    % 3. 通过真正的GUI滑块回调，检查风险曲线和时间指示同步移动。
    k=min(11,numel(st.D.times));
    set(st.slider,'Value',k);
    callback=get(st.slider,'Callback');
    callback(st.slider,[]);
    st=guidata(f);
    assert(st.frame==k,'第%d个场景滑块未更新到目标帧。',i);
    x=get(st.graphics.curves.cursorPath,'XData');
    assert(max(abs(x-st.D.times(k)))<1e-10, ...
        '第%d个场景路径风险时间游标未移动。',i);
    visibleCount=0;
    for j=1:numel(st.graphics.curves.path)
        xd=get(st.graphics.curves.path(j).progress,'XData');
        if numel(xd)>1,visibleCount=visibleCount+1;end
    end
    assert(visibleCount>=1,'第%d个场景候选动作风险曲线没有逐帧增长。',i);

    % 4. 逐帧跳转不应产生新风险场，不应破坏多车的轨迹与速度标签。
    hm2=findall(st.axField,'Tag','RiskLab_FastRiskSurface');
    assert(isequal(hm,hm2),'第%d个场景风险场被意外重建。',i);
    ego=findall(st.axTraffic,'Tag','RiskLab_Vehicle_EGO');
    assert(numel(ego)==1,'第%d个场景EGO车辆轮廓不可见。',i);
    speeds=findall(st.axTraffic,'Tag','RiskLab_SpeedLabel');
    assert(numel(speeds)>=2,'第%d个场景缺少多车速度标签。',i);
    fprintf('[PASS] %s：窗口、风险场、滑块、风险曲线和车辆显示均正常。\n',expected{i});
end
fprintf('v11三场景启动及逐帧更新回归检查通过。三个图窗已保留。\n');
ok=true;
end
