function fig=risk_lab_player(D,P)
% RISK_LAB_PLAYER  类似 highD 的逐帧交互播放器：播放、暂停、±1/±5帧、
% 帧滑块、帧号跳转、速度、循环播放、风险源切换、存FIG、导出MP4。
% 图中风险分布始终由 bounded_risk_field_v4 计算；不重标度、不伪造结果。
% MATLAB Figure/uicontrol，R2020b+；不依赖GUIDE、App Designer或额外工具箱。
n=numel(D.times);assert(n>=2,'播放器至少需要2帧。');
if strcmp(D.mode,'observed') && isfield(D,'view') && ...
        isfield(P.grid,'autoFitReal') && P.grid.autoFitReal
    % 真实数据自动视野是显式可关闭的；不再悄悄覆盖手工设定的P.grid.yRange。
    P.grid.xRange=D.view.xRange;P.grid.yRange=D.view.yRange;
end
% 真实数据没有可验证物理边界时不填入P.road.bounds。
fig=figure('Name',['Risk Lab | ' char(D.name)],'NumberTitle','off', ...
    'Color','w','Units','pixels','Position',P.plot.figPosition, ...
    'Visible','on','Resize','on','ToolBar','figure');
st=struct();st.D=D;st.frame=1;st.playing=false;
st.speed=P.gui.speed;st.loop=P.gui.loop;st.source='fullField';
st.fig=fig;st.cache=cell(n,1);st.cacheOrder=[];
st.graphics=struct(); % 新版的MATLAB原生图形句柄，逐帧只更新XData/YData/CData
st.focusDetail=focus_detail(D);
% 旧配置仍可直接使用，也可在risk_lab_config.m中添加这三个参数。
if ~isfield(P.plot,'riskAxesBottom'), P.plot.riskAxesBottom=.210; end
if ~isfield(P.plot,'riskAxesHeight'), P.plot.riskAxesHeight=.175; end
if ~isfield(P.plot,'riskAxesLabelGap_px'), P.plot.riskAxesLabelGap_px=8; end
st.P=P;
% 以role/ID而不是每帧的邻车序号组织轨迹；适配HighD/NGSIM邻车顺序变化。
st.otherTracks=build_other_tracks(D);
[st.X,st.Y]=meshgrid(P.grid.xRange(1):P.grid.dx:P.grid.xRange(2), ...
    P.grid.yRange(1):P.grid.dy:P.grid.yRange(2));
% 坐标轴采用normalized单位，底部预留uicontrol，不用tiledlayout遮挡按钮。
st.axTraffic=axes('Parent',fig,'Units','normalized','Position',[.065 .725 .82 .215]);
st.axField=axes('Parent',fig,'Units','normalized','Position',[.065 .445 .82 .215]);
st.axSources=axes('Parent',fig,'Units','normalized', ...
    'Position',[.075 P.plot.riskAxesBottom .36 P.plot.riskAxesHeight]);
st.axPaths=axes('Parent',fig,'Units','normalized', ...
    'Position',[.52 P.plot.riskAxesBottom .355 P.plot.riskAxesHeight]);
colormap(st.axField,P.plot.colorMap);caxis(st.axField,[0 1]);
st.cb=colorbar(st.axField,'eastoutside');st.cb.Label.String='Risk index [0,1]';
% 以下对象是Figure原生句柄，均可通过属性检查器编辑。
for a=[st.axTraffic,st.axField]
    % 注意：x/y 必须采用同一“米/像素”比例，否则4.7m×1.8m车身
    % 会看成正方形，旋转矩形会变成平行四边形，椭圆核看成圆。
    % DAR=1且X/YLim手动时，MATLAB通过调整绘图区大小（留白）保真，
    % 而不是拉伸数据。可以通过修改Figure尺寸或缩小xRange减少留白。
    set(a,'XLim',P.grid.xRange,'YLim',P.grid.yRange, ...
        'XLimMode','manual','YLimMode','manual');
    set_metric_aspect(a,P.plot.keepMetricAspect);
    box(a,'on');
    set(a,'FontName','Arial','FontSize',P.plot.fontSize,'YDir','normal');
end
for a=[st.axSources,st.axPaths]
    xlim(a,[D.times(1) D.times(end)]);ylim(a,[0 1.05]);
    set(a,'FontName','Arial','FontSize',P.plot.fontSize);grid(a,'on');box(a,'on');
end
% 第一排：播放控制。与highD GUI相同的操作习惯，不依赖GUIDE.fig。
st.play=uicontrol(fig,'Style','pushbutton','String','▶ 播放','Units','normalized', ...
    'Position',[.018 .098 .085 .043],'Callback',@(~,~)risk_lab_ui(fig,'toggle'));
btn(fig,'|<',.108,'first');btn(fig,'-5',.160,'skipback');
btn(fig,'<',.211,'prev');btn(fig,'>',.262,'next');
btn(fig,'+5',.313,'skipforward');btn(fig,'>|',.364,'last');
st.slider=uicontrol(fig,'Style','slider','Units','normalized', ...
    'Position',[.428 .104 .386 .028],'Min',1,'Max',n,'Value',1, ...
    'SliderStep',[1/(n-1) min(1,5/(n-1))], ...
    'Callback',@(src,~)risk_lab_ui(fig,'setframe',round(get(src,'Value'))));
st.frameText=uicontrol(fig,'Style','text','String',sprintf('1/%d',n), ...
    'Units','normalized','Position',[.822 .103 .068 .031], ...
    'BackgroundColor','w','FontSize',10);
st.frameEdit=uicontrol(fig,'Style','edit','String','1','Units','normalized', ...
    'Position',[.897 .101 .075 .036],'BackgroundColor','w', ...
    'Callback',@(src,~)risk_lab_ui(fig,'jump',get(src,'String')));
% 第二排：速度、风险类型、循环及导出。
uicontrol(fig,'Style','text','String','播放速度','Units','normalized', ...
    'Position',[.017 .044 .065 .032],'BackgroundColor','w');
st.speedControl=uicontrol(fig,'Style','popupmenu', ...
    'String',{'0.25x','0.5x','1x','2x','4x'},'Value',3,'Units','normalized', ...
    'Position',[.085 .048 .075 .029], ...
    'Callback',@(src,~)risk_lab_ui(fig,'speed',get(src,'Value')));
uicontrol(fig,'Style','text','String','风险源','Units','normalized', ...
    'Position',[.180 .044 .053 .032],'BackgroundColor','w');
st.sourceControl=uicontrol(fig,'Style','popupmenu','Units','normalized', ...
    'Position',[.234 .049 .160 .029], 'Value',1, ...
    'String',{'综合风险','空间占用','道路外缘','相对接近','车身冲突'}, ...
    'Callback',@(src,~)risk_lab_ui(fig,'source',get(src,'Value')));
st.loopControl=uicontrol(fig,'Style','checkbox','Units','normalized', ...
    'String','循环','Position',[.412 .045 .068 .034],'Value',double(st.loop), ...
    'BackgroundColor','w','Callback',@(src,~)risk_lab_ui(fig,'loop',get(src,'Value')));
st.saveButton=uicontrol(fig,'Style','pushbutton','String','保存 .fig', ...
    'Units','normalized','Position',[.51 .041 .107 .040], ...
    'Callback',@(~,~)risk_lab_ui(fig,'savefig'));
st.snapshotButton=uicontrol(fig,'Style','pushbutton','String','保存当前帧', ...
    'Units','normalized','Position',[.625 .041 .117 .040], ...
    'Callback',@(~,~)risk_lab_ui(fig,'snapshot'));
st.exportButton=uicontrol(fig,'Style','pushbutton','String','导出 MP4', ...
    'Units','normalized','Position',[.75 .041 .107 .040], ...
    'Callback',@(~,~)risk_lab_ui(fig,'export'));
st.info=uicontrol(fig,'Style','text','Units','normalized', ...
    'Position',[.862 .043 .120 .037],'BackgroundColor','w', ...
    'String','暂停 | 可逐帧回看');
% 定时器只负责前进一帧；用户拖滑块可随时打断。
period=playback_period(D,P.gui.speed);
st.timer=timer('ExecutionMode','fixedSpacing','Period',period,'BusyMode','drop', ...
    'TimerFcn',@(~,~)risk_lab_ui(fig,'tick'));
set(fig,'CloseRequestFcn',@(~,~)risk_lab_ui(fig,'close'));
if isfield(P.gui,'precomputeSynthetic') && P.gui.precomputeSynthetic && strcmp(D.mode,'synthetic')
    % 仅27帧受控场景在创建窗口时缓存全部计算结果；
    % HighD/NGSIM真实事件可能很长，按需惰性缓存。
    for kk=1:n
        st.cache{kk}=calculate_risk_frame(st,kk);
    end
    st.cacheOrder=1:n;
end
if isfield(P.plot,'fastRenderer') && P.plot.fastRenderer
    % 快速绘图对象初始化失败时，回退为兼容的contourf方式；
    % 不让一个图形属性错误中断CF/CI/LC全部窗口的启动。
    try
        st.graphics=init_fast_graphics(st);
    catch ME
        warning('RiskLab:FastInitFallback', ...
            '快速绘图初始化失败，改用contourf：%s',ME.message);
        st.P.plot.fastRenderer=false;
        st.graphics=struct();
        cla(st.axTraffic);cla(st.axField);
    end
end
st.graphics.curves=init_risk_curves(st.axSources,st.axPaths,D,st.focusDetail);
guidata(fig,st);
risk_lab_render(fig);
fig.SizeChangedFcn=@(src,~)layout_risk_axes(src);
layout_risk_axes(fig);
if ~P.gui.startPaused,risk_lab_ui(fig,'toggle');end
end

function layout_risk_axes(fig)
% Position是绘图区。TightInset(2)包含其下方的刻度和xlabel。
if ~isgraphics(fig),return;end
st=guidata(fig);
if isempty(st),return;end
axesPair=[st.axSources,st.axPaths];
if ~all(isgraphics(axesPair)),return;end
figPixels=getpixelposition(fig);
controls=findall(fig,'Type','uicontrol');
controlTop=0;
for k=1:numel(controls)
    p=controls(k).Position;
    controlTop=max(controlTop,p(2)+p(4));
end
inset=max(st.axSources.TightInset(2),st.axPaths.TightInset(2));
bottom=max(st.P.plot.riskAxesBottom,controlTop+inset+ ...
    st.P.plot.riskAxesLabelGap_px/max(figPixels(4),1));
height=min(st.P.plot.riskAxesHeight,max(.065,.402-bottom));
for ax=axesPair
    pos=ax.Position;
    ax.Position=[pos(1),bottom,pos(3),height];
end
end

function Q=focus_detail(D)
Q=D.detail;
if strcmp(D.mode,'synthetic')
    Q=Q(Q.action==string(D.actions(D.focus).name),:);
end
end

function btn(fig,label,x,action)
uicontrol(fig,'Style','pushbutton','String',label,'Units','normalized', ...
    'Position',[x .100 .047 .038], ...
    'Callback',@(~,~)risk_lab_ui(fig,action));
end

function seconds=playback_period(D,speed)
dt=median(diff(D.times));
seconds=max(0.035,dt/max(0.1,speed));
end

function risk_lab_ui(fig,action,varargin)
% 所有按钮使用同一个事件分发入口；不嵌套越来越多的回调函数。
if ~isgraphics(fig),return;end
st=guidata(fig);if isempty(st),return;end
n=numel(st.D.times);wasPlaying=st.playing;
switch action
    case 'toggle'
        if st.playing
            st.playing=false;stop_timer(st.timer);
        else
            if st.frame>=n,st.frame=1;end
            st.playing=true;set(st.timer,'Period',playback_period(st.D,st.speed));
            start(st.timer);
        end
    case 'tick'
        if ~st.playing,return;end
        if st.frame==n
            if st.loop,st.frame=1;else,st.playing=false;stop_timer(st.timer);end
        else,st.frame=st.frame+1;end
    case 'setframe'
        st.frame=max(1,min(n,round(varargin{1})));
    case 'jump'
        v=str2double(string(varargin{1}));
        if isfinite(v),st.frame=max(1,min(n,round(v)));end
    case 'first', st.frame=1;
    case 'last', st.frame=n;
    case 'prev', st.frame=max(1,st.frame-1);
    case 'next', st.frame=min(n,st.frame+1);
    case 'skipback',st.frame=max(1,st.frame-5);
    case 'skipforward',st.frame=min(n,st.frame+5);
    case 'speed'
        speeds=[.25,.5,1,2,4];st.speed=speeds(varargin{1});
        if st.playing,stop_timer(st.timer);end
        set(st.timer,'Period',playback_period(st.D,st.speed));
        if st.playing,start(st.timer);end
    case 'source'
        names={'fullField','occupancy','roadEdge','relativeClosing','bodyConflict'};
        st.source=names{varargin{1}};
    case 'loop',st.loop=logical(varargin{1});
    case 'savefig'
        out=st.P.video.outputDir;if ~isfolder(out),mkdir(out);end
        file=fullfile(out,[safe_filename(st.D.name) '_interactive.fig']);
        % timer对象不应被保存为可恢复的后台播放进程。
        savefig(fig,file);
        fprintf('可编辑Figure保存：%s\n',file);return;
    case 'snapshot'
        out=st.P.video.outputDir;if ~isfolder(out),mkdir(out);end
        file=fullfile(out,sprintf('%s_frame_%04d.png',safe_filename(st.D.name),st.frame));
        exportgraphics(fig,file,'Resolution',250);
        fprintf('当前帧图像：%s\n',file);return;
    case 'export'
        if st.playing,stop_timer(st.timer);st.playing=false;end
        guidata(fig,st);risk_lab_export(fig);return;
    case 'close'
        stop_timer(st.timer);if isvalid(st.timer),delete(st.timer);end
        set(fig,'CloseRequestFcn','');delete(fig);return
end
if ~isgraphics(fig),return;end
set(st.play,'String',ternary(st.playing,'❚❚ 暂停','▶ 播放'));
set(st.slider,'Value',st.frame);
set(st.frameText,'String',sprintf('%d/%d',st.frame,n));
set(st.frameEdit,'String',num2str(st.frame));
set(st.info,'String',sprintf('%s | %.2f s',ternary(st.playing,'播放','暂停'),st.D.times(st.frame)));
guidata(fig,st);
% GUI可关闭/暂停/拖动滑块；每次仅更新当前帧，不卡死在while循环。
risk_lab_render(fig);
end

function stop_timer(t)
if isvalid(t) && strcmp(t.Running,'on'),stop(t);end
end
function y=ternary(tf,a,b)
if tf,y=a;else,y=b;end
end
function f=safe_filename(s)
f=regexprep(char(string(s)),'[^A-Za-z0-9_\-]','_');
end

function risk_lab_export(fig)
% 单独导出，播放界面本身不会因为导出而关闭。
st=guidata(fig);old=st.frame;
out=st.P.video.outputDir;if ~isfolder(out),mkdir(out);end
file=fullfile(out,[safe_filename(st.D.name) '_interactive_replay.mp4']);
try
    w=VideoWriter(file,'MPEG-4');w.FrameRate=st.P.video.frameRate;w.Quality=st.P.video.quality;
    open(w);
    for k=1:numel(st.D.times)
        if ~isgraphics(fig),break;end
        st=guidata(fig);st.frame=k;guidata(fig,st);
        risk_lab_render(fig);drawnow;
        shot=getframe(fig);
        for r=1:st.P.video.repeatEachFrame,writeVideo(w,shot);end
    end
    close(w);fprintf('输出MP4：%s\n',file);
catch ME
    warning('MP4导出失败：%s',ME.message);
    if exist('w','var'),try,close(w);catch,end,end
end
if isgraphics(fig)
    st=guidata(fig);st.frame=old;guidata(fig,st);risk_lab_render(fig);
end
end

function risk_lab_render(fig)
% 绘图函数不改变已由用户手动修改的xlim/ylim与figure尺寸。
st=guidata(fig);D=st.D;P=st.P;k=st.frame;t=D.times(k);
egoDetail=st.focusDetail(k,:);
% 同步帧号、时间滑块：导出MP4和跳转都显示真实当前帧。
set(st.slider,'Value',k);
set(st.frameText,'String',sprintf('%d/%d',k,numel(D.times)));
set(st.frameEdit,'String',num2str(k));
set(st.info,'String',sprintf('%s | %.2f s',ternary(st.playing,'播放','暂停'),t));
if isempty(st.cache{k})
    F=calculate_risk_frame(st,k);
    st.cache{k}=F;st.cacheOrder=[st.cacheOrder,k];
    if numel(st.cacheOrder)>P.gui.maxCacheFrames
        old=st.cacheOrder(1);st.cache{old}=[];st.cacheOrder(1)=[];
    end
    guidata(fig,st);
else
    F=st.cache{k};
end
if isfield(P.plot,'fastRenderer') && P.plot.fastRenderer
    try
        update_fast_view(st.graphics.traffic,D,P,k,st.otherTracks);
        update_fast_view(st.graphics.field,D,P,k,st.otherTracks);
        update_fast_field(st.graphics.field,F,st.source,t,egoDetail);
    catch ME
        % 若某个MATLAB版本不支持特定surface属性，仍保持播放器可用；
        % 明确警告一次并切换慢速绘制，不静默吞掉数值计算错误。
        warning('RiskLab:FastRenderFallback', ...
            '快速绘图在第%d帧失败，已自动回退为contourf：%s',k,ME.message);
        st.P.plot.fastRenderer=false;
        guidata(fig,st);
        P=st.P;
        risk_lab_draw_traffic(st.axTraffic,D,P,k,st.otherTracks);
        risk_lab_draw_field(st.axField,st.X,st.Y,D,P,k,F,st.source,st.otherTracks,egoDetail);
    end
else
    % 用户主动选择绘制严格contourf等值填色时使用此路径。
    risk_lab_draw_traffic(st.axTraffic,D,P,k,st.otherTracks);
    risk_lab_draw_field(st.axField,st.X,st.Y,D,P,k,F,st.source,st.otherTracks,egoDetail);
end
update_risk_curves(st.graphics.curves,t);
% 播放与滑块均触发同一渲染链；避免图窗尚未绘制而看似全空。
drawnow limitrate;
end

function risk_lab_draw_traffic(ax,D,P,k,tracks)
% 当前交通状态：道路+所有车辆已走轨迹+各候选轨迹+瞬时速度。
% 使用原生plot/patch/text，不使用静态图片；编辑Figure不受影响。
limx=xlim(ax);limy=ylim(ax); % 保留用户通过Figure修改的当前视野
cla(ax);hold(ax,'on');draw_road(ax,D.road,P,false);
plot_all_trajectories(ax,D,P,k,tracks);
plot_vehicles(ax,D,k,P);
fix_spatial_view(ax,limx,limy,P);
set(ax,'Layer','top');box(ax,'on');
title(ax,sprintf('A  Traffic state & all vehicle paths | t = %.2f s',D.times(k)), ...
    'FontWeight','bold');xlabel(ax,'x (m)');ylabel(ax,'y (m)');
end

function risk_lab_draw_field(ax,X,Y,D,P,k,F,source,tracks,egoDetail)
% 当前风险场：先绘制场，再叠加全部车辆轨迹、道路标线与速度。
limx=xlim(ax);limy=ylim(ax);
cla(ax);hold(ax,'on');draw_road(ax,D.road,P,true);
[Z,heading]=field_display(F,source,D.times(k),egoDetail);
if any(isfinite(Z(:)))
    contourf(ax,X,Y,Z,P.plot.levels,'LineStyle','none');
end
colormap(ax,P.plot.colorMap);caxis(ax,[0 1]);
% 道路/车道线必须在风险填色之后再次叠加，不能被contourf遮挡。
draw_lane_lines(ax,D.road,P,true);
plot_all_trajectories(ax,D,P,k,tracks);
plot_vehicles(ax,D,k,P);
fix_spatial_view(ax,limx,limy,P);
title(ax,heading,'Interpreter','none','FontWeight','bold');
xlabel(ax,'x (m)');ylabel(ax,'y (m)');
end

function draw_road(ax,road,P,isMap)
x=P.grid.xRange;y=P.grid.yRange;
if isMap,c=[.95 .95 .95];else,c=[.90 .92 .93];end
if numel(road.bounds)==2 && all(isfinite(road.bounds))
    b=sort(road.bounds);
    patch(ax,[x(1),x(2),x(2),x(1)],[b(1) b(1) b(2) b(2)],c, ...
        'EdgeColor','none','HandleVisibility','off');
else
    patch(ax,[x(1),x(2),x(2),x(1)],[y(1) y(1) y(2) y(2)],c, ...
        'EdgeColor','none','HandleVisibility','off');
end
draw_lane_lines(ax,road,P,isMap);
end
function draw_lane_lines(ax,road,P,isMap)
x=P.grid.xRange;
if isMap,c=[1 1 1];else,c=[.35 .39 .42];end
if numel(road.bounds)==2 && all(isfinite(road.bounds))
    for z=road.bounds
        plot(ax,x,[z z],'-','LineWidth',1.6,'Color',c,'HandleVisibility','off');
    end
end
if isfield(road,'laneLines') && ~isempty(road.laneLines)
    lanes=road.laneLines;
elseif isfield(road,'divider') && isfinite(road.divider)
    lanes=road.divider;
else,lanes=[];end
for z=lanes
    plot(ax,x,[z z],'--','LineWidth',1.1,'Color',c,'HandleVisibility','off');
end
end

function tracks=build_other_tracks(D)
% 将每帧重新排序的邻车恢复为连续身份轨迹。
% synthetic: LEAD/CUT/FRONT/REAR；observed: ID123等稳定ID。
% 没有记录的时刻以NaN填充，plot不会跨过轨迹缺口连线。
n=numel(D.times);
ids=strings(0,1);
for k=1:n
    ids=[ids;string(D.roles{k}(:))]; %#ok<AGROW>
end
ids=unique(ids,'stable');ids(ids=="")=[];
empty=struct('id','','states',nan(n,7));
tracks=repmat(empty,numel(ids),1);
for j=1:numel(ids)
    tracks(j).id=char(ids(j));
end
for k=1:n
    names=string(D.roles{k}(:)); O=D.others{k};
    if numel(names)~=size(O,1)
        error('第%d帧邻车数量与稳定身份数量不一致。',k);
    end
    for j=1:numel(names)
        ix=find(ids==names(j),1,'first');
        if ~isempty(ix),tracks(ix).states(k,:)=O(j,:);end
    end
end
end

function plot_all_trajectories(ax,D,P,k,tracks)
% 两个空间视图共用同一套轨迹：已走轨迹=实线；未来/后续=淡虚线。
% 对真实数据，淡虚线仅表示事后录制的未来轨迹，不是模型预测。
if P.plot.showAlternativePath && ~isempty(D.actions)
    for a=1:numel(D.actions)
        if a==D.focus,continue;end
        xy=D.actions(a).states(:,1:2);
        plot(ax,xy(:,1),xy(:,2),'--','Color',[.54 .54 .54], ...
            'LineWidth',1.15,'Tag','RiskLab_AlternativeEgoPath', ...
            'HandleVisibility','off');
    end
end
% EGO历史（实线）与条件/已观测未来轨迹（虚线）
plot_track(ax,D.ego,k,[0 .75 .84],'EGO',P);
% 保持车辆身份一致，不再假定第j辆邻车在每一帧都还是同一辆。
if P.plot.showOtherPaths
    for j=1:numel(tracks)
        plot_track(ax,tracks(j).states,k,vehicle_color(tracks(j).id), ...
            tracks(j).id,P);
    end
end
end

function plot_track(ax,states,k,color,id,P)
% 单个目标的历史+完整轨迹；保留缺测NaN作为自动断线位置。
n=size(states,1);
if P.plot.showFutureOtherPaths && k<n
    % 保持原色相，但使用淡化虚线与已发生轨迹区别。
    faded=0.62*color+0.38*[1 1 1];
    plot(ax,states(k:end,1),states(k:end,2),'--', ...
        'Color',faded,'LineWidth',1.05, ...
        'Tag',['RiskLab_FutureTrack_' safe_filename(id)],'HandleVisibility','off');
end
plot(ax,states(1:k,1),states(1:k,2),'-', ...
    'Color',color,'LineWidth',P.plot.trackLineWidth, ...
    'Tag',['RiskLab_HistoryTrack_' safe_filename(id)],'HandleVisibility','off');
end

function fix_spatial_view(ax,xrange,yrange,P)
% 旧版contourf后也必须重新应用米制等比例，而不能axis normal。
set(ax,'XLim',xrange,'YLim',yrange,'XLimMode','manual','YLimMode','manual');
set_metric_aspect(ax,P.plot.keepMetricAspect);
end

function set_metric_aspect(ax,keepMetricAspect)
% 手工XLim/YLim和等米制比例可同时满足：让图框留白而非缩放x/y。
if keepMetricAspect
    set(ax,'PlotBoxAspectRatioMode','auto', ...
        'DataAspectRatio',[1 1 1],'DataAspectRatioMode','manual');
else
    set(ax,'DataAspectRatioMode','auto','PlotBoxAspectRatioMode','auto');
end
end

function F=calculate_risk_frame(st,k)
% 与v9完全相同的数值计算，仅抽成独立函数便于预缓存。
D=st.D;P=st.P;
snap=struct('ego',D.ego(k,:),'others',D.others{k}, ...
    'roadHeading',D.road.heading,'X',st.X,'Y',st.Y);
if numel(D.road.bounds)==2 && all(isfinite(D.road.bounds))
    snap.roadLateralBounds=D.road.bounds;
end
F=bounded_risk_field_v4(snap,P.field);
end

function plot_vehicles(ax,D,k,P)
make_vehicle(ax,D.ego(k,:),'EGO',P);
O=D.others{k};roles=D.roles{k};
for j=1:size(O,1)
    make_vehicle(ax,O(j,:),roles{j},P);
end
end
function make_vehicle(ax,V,role,P)
% 黑色轮廓车辆；显示当前帧实际车速，不取预测轨迹均速。
L=V(6);W=V(7);local=[-L/2,-W/2;L/2,-W/2;L/2,W/2;-L/2,W/2];
c=cos(V(5));s=sin(V(5));xy=local*[c s;-s c]+V(1:2);
color=vehicle_color(role);
patch(ax,xy(:,1),xy(:,2),color,'EdgeColor','k', ...
    'FaceAlpha',.91,'LineWidth',1.4,'HandleVisibility','off', ...
    'Tag',['RiskLab_Vehicle_' safe_filename(role)]);
text(ax,V(1),V(2),char(string(role)),'FontSize',8,'FontWeight','bold', ...
    'HorizontalAlignment','center','Color','k','Interpreter','none', ...
    'HandleVisibility','off','Tag','RiskLab_RoleLabel');
if isfield(P.plot,'showVelocityArrows') && P.plot.showVelocityArrows
    % 箭头表示当前速度方向；固定物理时间尺度便于不同车辆横向比较。
    quiver(ax,V(1),V(2),V(3)*P.plot.velocityArrowSeconds, ...
        V(4)*P.plot.velocityArrowSeconds,0, ...
        'Color',color,'LineWidth',1.25,'MaxHeadSize',0.6, ...
        'Tag','RiskLab_VelocityArrow','HandleVisibility','off');
end
if isfield(P.plot,'showVehicleSpeeds') && P.plot.showVehicleSpeeds
    v=hypot(V(3),V(4));unit='m/s';
    if isfield(P.plot,'speedUnit') && strcmpi(P.plot.speedUnit,'km/h')
        v=v*3.6;unit='km/h';
    end
    % 放在车身上缘之外，与车身角色文字分离；两个空间图都显示。
    label=sprintf('%.1f %s',v,unit);
    offset=0.5*(L*abs(sin(V(5)))+W*abs(cos(V(5))))+0.22;
    text(ax,V(1),V(2)+offset,label,'FontSize',P.plot.speedFontSize, ...
        'HorizontalAlignment','center','VerticalAlignment','bottom', ...
        'Color',[.12 .12 .12],'BackgroundColor','w','Margin',1, ...
        'Clipping','on','Interpreter','none', ...
        'HandleVisibility','off','Tag','RiskLab_SpeedLabel');
end
end

function color=vehicle_color(role)
% 轨迹颜色与车身颜色一致；真实ID默认使用可辨别的中性色。
switch upper(char(string(role)))
    case 'EGO',color=[0 .86 .94];
    case 'LEAD',color=[.99 .82 .05];
    case 'CUT',color=[.96 .27 .68];
    case 'FRONT',color=[.28 .81 .28];
    case 'REAR',color=[1 .48 .12];
    otherwise
        % 实车ID由稳定字符串确定颜色，不随逐帧邻车排序而改变。
        code=double(char(string(role)));
        colorMap=lines(12);color=colorMap(mod(sum(code),12)+1,:);
end
end

% ========================================================================
% v12 FAST RENDERER: 固定色标的二维 image + 原生图形句柄复用
% 本段只负责图形句柄的初始化/更新，不修改任何风险计算公式。
% 保留单文件组织，方便修改演示样式，避免数十个分散绘图文件。
% ========================================================================
function G=init_fast_graphics(st)
D=st.D;P=st.P;
G.traffic=init_fast_view(st.axTraffic,D,P,st.X,st.Y,false,st.otherTracks);
G.field=init_fast_view(st.axField,D,P,st.X,st.Y,true,st.otherTracks);
end

function g=init_fast_view(ax,D,P,X,Y,isField,tracks)
% 只调用一次。道路、车道线、风险曲面和所有车辆图形句柄长期存在。
hold(ax,'on');
draw_road(ax,D.road,P,isField);
g=struct();g.ax=ax;g.isField=isField;
if isField
    % v12修复：使用二维 image 而非 ZData=0 的 surface。
    % 之前 surface、道路 patch 与车辆 patch 都在 z=0 平面，部分 MATLAB
    % 图形后端会出现深度竞争/遮挡：CData非零，但肉眼看不到风险颜色。
    % image 无需 Z 缓冲，创建顺序保证其位于路面 patch 上方、
    % 车道线/车辆轨迹/车辆轮廓下方。每帧仅更新 CData 与 AlphaData。
    % 注意：CDataMapping='scaled' + CLim=[0,1] 是绝对风险映射，
    % 不会把低风险重新拉伸成高风险；原始矩阵来自 bounded_risk_field_v4。
    g.map=image(ax,'XData',[X(1,1),X(1,end)], ...
        'YData',[Y(1,1),Y(end,1)], ...
        'CData',zeros(size(X)),'CDataMapping','scaled', ...
        'AlphaData',zeros(size(X)),'AlphaDataMapping','none', ...
        'Visible','on','Tag','RiskLab_FastRiskSurface', ...
        'HandleVisibility','off');
    set(ax,'CLim',[0 1],'CLimMode','manual','YDir','normal');
    % 车道线作为单独的线对象，必须置于风险曲面之上。
    draw_lane_lines(ax,D.road,P,true);
else
    g.map=[];
end

% 候选动作路径是静态的，只创建一次。
if P.plot.showAlternativePath && ~isempty(D.actions)
    for a=1:numel(D.actions)
        if a==D.focus,continue;end
        xy=D.actions(a).states(:,1:2);
        line(ax,xy(:,1),xy(:,2),'LineStyle','--', ...
            'Color',[.55 .55 .55],'LineWidth',1.10, ...
            'Tag','RiskLab_AlternativeEgoPath','HandleVisibility','off');
    end
end

% 显式构建cell，适配完全没有邻车的HighD/NGSIM事件。
allIds=cell(numel(tracks)+1,1);allStates=cell(numel(tracks)+1,1);
allIds{1}='EGO';allStates{1}=D.ego;
for ii=1:numel(tracks)
    allIds{ii+1}=tracks(ii).id;
    allStates{ii+1}=tracks(ii).states;
end
actors=repmat(struct('id','','states',[], 'history',[], ...
    'future',[], 'patch',[], 'roleText',[], 'speedText',[], 'arrow',[]), ...
    numel(allIds),1);
for j=1:numel(allIds)
    id=char(allIds{j});S=allStates{j};c=vehicle_color(id);
    actors(j).id=id;actors(j).states=S;
    actors(j).history=line(ax,nan,nan,'LineStyle','-', ...
        'Color',c,'LineWidth',P.plot.trackLineWidth, ...
        'Tag',['RiskLab_HistoryTrack_' safe_filename(id)], ...
        'HandleVisibility','off');
    actors(j).future=line(ax,nan,nan,'LineStyle','--', ...
        'Color',.62*c+.38,'LineWidth',1.0, ...
        'Tag',['RiskLab_FutureTrack_' safe_filename(id)], ...
        'HandleVisibility','off');
    actors(j).patch=patch(ax,nan(4,1),nan(4,1),c, ...
        'EdgeColor',[.02 .02 .03],'LineWidth',1.35, ...
        'FaceAlpha',.92,'Tag',['RiskLab_Vehicle_' safe_filename(id)], ...
        'HandleVisibility','off');
    actors(j).roleText=text(ax,nan,nan,'','HorizontalAlignment','center', ...
        'FontSize',8,'FontWeight','bold','Color',[.05 .05 .05], ...
        'Interpreter','none','Tag','RiskLab_RoleLabel', ...
        'Clipping','on','HandleVisibility','off');
    actors(j).speedText=text(ax,nan,nan,'','HorizontalAlignment','center', ...
        'VerticalAlignment','bottom','FontSize',P.plot.speedFontSize, ...
        'Color',[.12 .12 .12],'BackgroundColor','w','Margin',1, ...
        'Interpreter','none','Tag','RiskLab_SpeedLabel', ...
        'Clipping','on','HandleVisibility','off');
    if P.plot.showVelocityArrows
        actors(j).arrow=quiver(ax,nan,nan,0,0,0,'Color',c, ...
            'LineWidth',1.20,'Tag','RiskLab_VelocityArrow', ...
            'HandleVisibility','off');
    else
        actors(j).arrow=[];
    end
end
g.actors=actors;
set(ax,'XLim',P.grid.xRange,'YLim',P.grid.yRange, ...
    'XLimMode','manual','YLimMode','manual');
set_metric_aspect(ax,P.plot.keepMetricAspect);
set(ax,'YDir','normal','Layer','top','SortMethod','childorder');
box(ax,'on');
xlabel(ax,'x (m)');ylabel(ax,'y (m)');
if isField
    g.title=title(ax,'B  Risk field','FontWeight','bold','Interpreter','none');
else
    g.title=title(ax,'A  Traffic state','FontWeight','bold');
end
end

function update_fast_view(g,D,P,k,tracks) %#ok<INUSD>
% 后续每一帧只更新现有句柄，不cla、不刷新图例、不重新绘制道路。
for j=1:numel(g.actors)
    a=g.actors(j);S=a.states;
    % 在真实数据中，有些邻车只在事件的部分时间出现。
    if k>size(S,1),continue;end
    if P.plot.showOtherPaths || j==1
        set(a.history,'XData',S(1:k,1),'YData',S(1:k,2),'Visible','on');
        if P.plot.showFutureOtherPaths && k<size(S,1)
            set(a.future,'XData',S(k:end,1),'YData',S(k:end,2),'Visible','on');
        else
            set(a.future,'XData',nan,'YData',nan,'Visible','off');
        end
    end
    V=S(k,:);
    if numel(V)<7 || any(~isfinite(V)) || V(6)<=0 || V(7)<=0
        set(a.patch,'Visible','off');
        set(a.roleText,'Visible','off');
        set(a.speedText,'Visible','off');
        if ~isempty(a.arrow),set(a.arrow,'Visible','off');end
        continue
    end
    xy=vehicle_corners(V);
    set(a.patch,'XData',xy(:,1),'YData',xy(:,2),'Visible','on');
    set(a.roleText,'Position',[V(1),V(2),0], ...
        'String',a.id,'Visible','on');
    speed=hypot(V(3),V(4));unit=P.plot.speedUnit;
    if strcmpi(unit,'km/h'),speed=3.6*speed;end
    dh=.5*(V(6)*abs(sin(V(5)))+V(7)*abs(cos(V(5))))+.20;
    set(a.speedText,'Position',[V(1),V(2)+dh,0], ...
        'String',sprintf('%.1f %s',speed,unit), ...
        'Visible',ternary(P.plot.showVehicleSpeeds,'on','off'));
    if ~isempty(a.arrow)
        set(a.arrow,'XData',V(1),'YData',V(2), ...
            'UData',V(3)*P.plot.velocityArrowSeconds, ...
            'VData',V(4)*P.plot.velocityArrowSeconds, ...
            'Visible','on');
    end
end
if g.isField
    g.title.String=sprintf('B  Current risk field | t = %.2f s',D.times(k));
else
    g.title.String=sprintf('A  All vehicles and trajectories | t = %.2f s',D.times(k));
end
% 默认不覆盖用户在Figure工具栏中手动调整的XLim/YLim。
% 可选择自动跟随EGO，此时只改变x显示范围，保持yRange与等米制比例。
if P.plot.followEgo
    center=D.ego(k,1);
    set(g.ax,'XLim',center+[-.50 .50]*P.plot.followWindow_m);
end
end

function xy=vehicle_corners(V)
% 二维刚性旋转：相邻车身边在物理坐标下始终互相垂直。
% 视觉上的平行四边形只可能由x/y不同像素比例造成，而非角点公式。
L=V(6);W=V(7);h=V(5);
local=[-L/2,-W/2;L/2,-W/2;L/2,W/2;-L/2,W/2];
R=[cos(h),sin(h);-sin(h),cos(h)];
xy=local*R+V(1:2);
end

function update_fast_field(g,F,source,t,egoDetail)
[Z,heading]=field_display(F,source,t,egoDetail);
if isempty(g.map),return;end
% 缺少真实物理边界时 edge 风险不可见，不用填0冒充安全。
% image 显示：AlphaData=1表示真实计算值；NaN 区域透明，露出路面。
% 不再使用与道路 patch 共面的 surface，避免风险场数值存在却不可见。
valid=isfinite(Z);
C=double(Z);C(~valid)=0;
set(g.map,'CData',C,'AlphaData',double(valid),'Visible','on');
% 必须锁定绝对色标，避免在帧间自动变色；仅使用固定 jet(256)。
set(g.ax,'CLim',[0 1],'CLimMode','manual');
g.title.String=heading;
end

function [Z,heading]=field_display(F,source,t,Q)
name=source;
switch source
    case 'fullField'
        if ~F.edgeObserved, name='partialField'; end
        column='bounded_risk';
    case 'occupancy'
        column='occupancy';
    case 'roadEdge'
        column='road_edge';
    case 'relativeClosing'
        column='relative_closing';
    case 'bodyConflict'
        column='body_conflict';
end
Z=F.(name);
value=Q.(column);
point='unavailable';
if isfinite(value), point=sprintf('%.3f',value); end
heading=sprintf('B  %s | t = %.2f s | EGO center = %s | scale [0,1]',name,t,point);
end

function G=init_risk_curves(ax1,ax2,D,Q)
% 快速热图和contourf共用曲线、图例及时间游标。
T=D.detail;G=struct();
G.source=struct('t',{},'y',{},'progress',{});
G.path=struct('t',{},'y',{},'progress',{});
cols={'occupancy','road_edge','relative_closing','body_conflict','bounded_risk'};
names={'Occupancy','Road edge','Closing','Conflict','Total risk'};
if ~all(Q.edge_observed), names{5}='Total risk (partial)'; end
cl=[.13 .50 .77;.2 .66 .35;.88 .34 .10;.61 .29 .68;.12 .12 .12];
widths=[1.9 1.9 1.9 1.9 2.5];
hold(ax1,'on');
for j=1:numel(cols)
    xx=Q.time_s;yy=Q.(cols{j});c=cl(j,:);
    line(ax1,xx,yy,'Color',.6*c+.4,'LineWidth',1.0, ...
        'LineStyle',':','HandleVisibility','off');
    h=line(ax1,nan,nan,'Color',c,'LineWidth',widths(j), ...
        'DisplayName',names{j});
    G.source(j).t=xx;G.source(j).y=yy;G.source(j).progress=h;
end
G.cursorSource=line(ax1,[0 0],[0 1.05],'Color',[.20 .20 .20], ...
    'LineStyle',':','HandleVisibility','off');
legend(ax1,[G.source.progress],names,'Location','northwest', ...
    'FontSize',8,'NumColumns',3,'Interpreter','none');
title(ax1,'C  Risk source evolution | EGO center');xlabel(ax1,'Time (s)');ylabel(ax1,'Index');
box(ax1,'on');grid(ax1,'on');
xlim(ax1,[D.times(1),D.times(end)]);ylim(ax1,[0 1.05]);

hold(ax2,'on');
if strcmp(D.mode,'synthetic')
    Cs=[0 .68 .73;.86 .34 .12;.52 .48 .68];
    nPaths=numel(D.actions);
else
    Cs=[0 .52 .69];nPaths=1;
end
for j=1:nPaths
    if strcmp(D.mode,'synthetic')
        Q=T(T.action==string(D.actions(j).name),:);
        label=char(D.actions(j).name);
    else
        Q=T;label='Observed action';
    end
    c=Cs(mod(j-1,size(Cs,1))+1,:);
    line(ax2,Q.time_s,Q.bounded_risk,'Color',.6*c+.4, ...
        'LineStyle',':','LineWidth',1.0,'HandleVisibility','off');
    h=line(ax2,nan,nan,'Color',c,'LineWidth',1.9, ...
        'DisplayName',label);
    G.path(j).t=Q.time_s;G.path(j).y=Q.bounded_risk;
    G.path(j).progress=h;
end
G.cursorPath=line(ax2,[0 0],[0 1.05],'Color',[.20 .20 .20], ...
    'LineStyle',':','HandleVisibility','off');
legend(ax2,[G.path.progress],'Location','northwest','FontSize',8,'Interpreter','none');
title(ax2,'D  Conditional / observed risk');xlabel(ax2,'Time (s)');ylabel(ax2,'Index');
box(ax2,'on');grid(ax2,'on');
xlim(ax2,[D.times(1),D.times(end)]);ylim(ax2,[0 1.05]);
end

function update_risk_curves(G,t)
for j=1:numel(G.source)
    q=G.source(j);mask=q.t<=t+1e-9;
    set(q.progress,'XData',q.t(mask),'YData',q.y(mask));
end
for j=1:numel(G.path)
    q=G.path(j);mask=q.t<=t+1e-9;
    set(q.progress,'XData',q.t(mask),'YData',q.y(mask));
end
set(G.cursorSource,'XData',[t t]);
set(G.cursorPath,'XData',[t t]);
end
