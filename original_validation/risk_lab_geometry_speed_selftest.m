function ok=risk_lab_geometry_speed_selftest()
% RISK_LAB_GEOMETRY_SPEED_SELFTEST
% 检查核心数学坐标、视频播放器显示比例、逐帧句柄复用。
% 在MATLAB运行，不依赖高D或NGSIM真实数据；不宣称是实测模型验证。
P=risk_lab_config();
P.gui.startPaused=true; P.plot.keepMetricAspect=true;
P.plot.fastRenderer=true;
D=risk_lab_evaluate(risk_lab_scenes('LC',P),P);
fig=risk_lab_player(D,P);
try
    st=guidata(fig);drawnow;
    a=st.axTraffic;b=st.axField;
    assert(all(abs(a.DataAspectRatio(1:2)-[1 1])<1e-10), ...
        '交通视图没有采用真实米制比例');
    assert(all(abs(b.DataAspectRatio(1:2)-[1 1])<1e-10), ...
        '风险视图没有采用真实米制比例');
    assert(max(abs(a.YLim-P.grid.yRange))<1e-6, ...
        '显示的yRange与配置不一致');
    assert(max(abs(b.YLim-P.grid.yRange))<1e-6, ...
        '风险图yRange与配置不一致');
    h=findall(a,'Tag','RiskLab_Vehicle_EGO');
    assert(numel(h)==1,'未找到唯一EGO车辆patch');
    countA=numel(allchild(a));countB=numel(allchild(b));
    % 换道中段车辆方向角非零，车身两边仍应垂直；长宽不变。
    set(st.slider,'Value',round(numel(D.times)*.5));
    cb=get(st.slider,'Callback');cb(st.slider,[]);
    st=guidata(fig);
    xy=[get(h,'XData')(:),get(h,'YData')(:)];
    side1=xy(2,:)-xy(1,:);side2=xy(3,:)-xy(2,:);
    assert(abs(dot(side1,side2))<1e-7,'旋转车辆角点不是直角');
    assert(abs(norm(side1)-P.ego(6))<1e-7,'车辆纵向长度变化');
    assert(abs(norm(side2)-P.ego(7))<1e-7,'车辆宽度变化');
    assert(numel(allchild(a))==countA && numel(allchild(b))==countB, ...
        '逐帧新增了图形对象，应仅更新现有句柄');
    % Resize以后米制比例仍不变。这里不强求绘图区铺满整个矩形。
    fig.Position=[70 60 1200 740];drawnow;
    assert(all(abs(a.DataAspectRatio(1:2)-[1 1])<1e-10), ...
        '缩放窗口后显示比例错误');
    % 风险面必须是固定对象，source切换也不能反复重建。
    hf=findall(b,'Tag','RiskLab_FastRiskSurface');
    assert(numel(hf)==1,'快速风险面不存在');
    control=st.sourceControl;
    set(control,'Value',2);
    sourceCb=get(control,'Callback');sourceCb(control,[]);
    assert(isequal(hf,findall(b,'Tag','RiskLab_FastRiskSurface')), ...
        '切换风险源时错误重建了整幅风险图');
    fprintf('[PASS] 米制几何、换道车身、窗口缩放、图形句柄复用及风险切换。\n');
    ok=true;
catch ME
    if isgraphics(fig),delete(fig);end
    rethrow(ME);
end
if isgraphics(fig),close(fig);end
% 额外检查CUT倾斜时的真实几何长宽；排除车辆角点公式错误。
Dci=risk_lab_evaluate(risk_lab_scenes('CI',P),P);
fci=risk_lab_player(Dci,P);
try
    st=guidata(fci);k=round(numel(Dci.times)/2);
    set(st.slider,'Value',k);cb=get(st.slider,'Callback');cb(st.slider,[]);
    h=findall(st.axTraffic,'Tag','RiskLab_Vehicle_CUT');
    assert(numel(h)==1,'CUT车身patch缺失');
    xy=[get(h,'XData')(:),get(h,'YData')(:)];
    e1=xy(2,:)-xy(1,:);e2=xy(3,:)-xy(2,:);
    assert(abs(dot(e1,e2))<1e-7,'CUT车身发生几何剪切');
    assert(abs(norm(e1)-P.ci.cut(6))<1e-7 && ...
        abs(norm(e2)-P.ci.cut(7))<1e-7,'CUT长宽异常');
    fprintf('[PASS] 切入车辆CUT倾斜时仍是旋转矩形。\n');
catch ME
    if isgraphics(fci),close(fci);end
    rethrow(ME);
end
if isgraphics(fci),close(fci);end
end
