function ok = risk_lab_field_display_selftest()
% RISK_LAB_FIELD_DISPLAY_SELFTEST v12 风险场可见性回归检查
% 用法: ok=risk_lab_field_display_selftest();
% 检查范围：CF/CI/LC 的数值矩阵、快速绘图对象类型、透明度、色标、
% 帧切换及风险源切换。不能替代人工确认 MATLAB Figure 的视觉显示。
% 本程序只调用旧风险计算核心，不更改风险模型定义。

P=risk_lab_config();
P.plot.fastRenderer=true;
P.gui.startPaused=true;
P.gui.precomputeSynthetic=false;
names={'CF','CI','LC'};

for i=1:numel(names)
    D=risk_lab_evaluate(risk_lab_scenes(names{i},P),P);
    fig=risk_lab_player(D,P);
    st=guidata(fig);
    assert(isgraphics(fig,'figure'),'未成功打开 %s 播放器。',names{i});

    % 注意：HandleVisibility=off 时不能用 findobj，应使用 findall。
    h=findall(st.axField,'Tag','RiskLab_FastRiskSurface');
    assert(numel(h)==1,'%s：风险场图形对象数量不是1。',names{i});
    assert(strcmp(get(h,'Type'),'image'), ...
        '%s：播放器仍使用旧版surface，检查 which -all risk_lab_player。',names{i});
    assert(strcmp(get(h,'Visible'),'on'),'%s：风险场对象被隐藏。',names{i});
    assert(strcmp(get(h,'CDataMapping'),'scaled'), ...
        '%s：风险场没有使用固定色标。',names{i});
    assert(max(abs(st.axField.CLim-[0 1]))<1e-12, ...
        '%s：风险场色标不是[0,1]。',names{i});

    [nValid,zMax]=check_pixels(h,names{i},'初始帧');
    k=min(12,numel(D.times));
    set(st.slider,'Value',k);
    cb=get(st.slider,'Callback');cb(st.slider,[]);
    st=guidata(fig);
    [nValid2,zMax2]=check_pixels(h,names{i},sprintf('第%d帧',k));
    assert(st.frame==k,'%s：滑块没有更新帧号。',names{i});

    % 通过原GUI回调切换到「空间占用」，而不是只修改内部状态。
    set(st.sourceControl,'Value',2);
    cb2=get(st.sourceControl,'Callback');cb2(st.sourceControl,[]);
    st=guidata(fig);
    assert(strcmp(st.source,'occupancy'),'%s：风险源切换失败。',names{i});
    [nOcc,maxOcc]=check_pixels(h,names{i},'空间占用');
    assert(maxOcc>0.1,'%s：有目标车辆，但空间占用未显示。',names{i});
    set(st.sourceControl,'Value',1);
    cb2(st.sourceControl,[]); % 恢复综合风险

    fprintf('[PASS] %s: 初始有效网格 %d, max %.3f; 第%d帧 %d, max %.3f; 占用 %d, max %.3f\n', ...
        names{i},nValid,zMax,k,nValid2,zMax2,nOcc,maxOcc);
end
fprintf('[PASS] CF/CI/LC 风险场的数据、透明度、固定色标与交互切换均通过静态对象检查。\n');
fprintf('请目视确认三幅Figure内风险图颜色确实可见；本测试不会自动关闭图窗。\n');
ok=true;
end

function [nValid,zMax]=check_pixels(h,scene,phase)
% 图像AlphaData=1的有效网格必须存在非零风险。
C=double(get(h,'CData'));
A=double(get(h,'AlphaData'));
assert(isequal(size(C),size(A)),'%s %s：风险矩阵和透明度尺寸不一致。',scene,phase);
valid=isfinite(C) & isfinite(A) & (A>0.5);
nValid=nnz(valid);
assert(nValid>50,'%s %s：有效风险网格过少。',scene,phase);
zMax=max(C(valid));
assert(isfinite(zMax)&&zMax>0.05, ...
    '%s %s：有效风险网格全部接近零。',scene,phase);
end
