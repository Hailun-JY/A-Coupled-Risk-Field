function fig = run_matched_risk_lab(matchId,resultRoot,visibility)
% 并排观察配对紧迫段和普通对照。可用配对编号直接打开任一样本。
if nargin<1, matchId=""; end
if nargin<2, resultRoot=""; end
if nargin<3, visibility='on'; end
matchId=string(matchId);
C=matched_v13_config();
addpath(C.modelRoot,'-begin');
[M,S,~,archive]=matched_v13_catalog(C.dataRoot);
if strlength(resultRoot)==0, resultRoot=latest_run(C.outputBase); end
parameters=risk_lab_config();
threshold=[NaN NaN];
hasFit=strlength(resultRoot)>0 && isfile(fullfile(resultRoot,"fit_parameters.mat"));
used=false(height(M),1);
if hasFit
    fit=load(fullfile(resultRoot,"fit_parameters.mat"),'theta','native','threshold');
    parameters(1)=matched_v13_params(parameters(1),fit.native);
    parameters(2)=matched_v13_params(parameters(1),fit.theta);
    threshold=fit.threshold(1:2);
    usedTable=readtable(fullfile(resultRoot,"selected_matches.csv"),'TextType','string');
    used=ismember(M.match_id,usedTable.match_id);
elseif strlength(resultRoot)>0
    error('找不到该验证目录中的标定参数：%s',resultRoot);
end

tasks=["transition","evolution","recognition"];
datasets=["ngsim","highd"];
scenes=["CarFollowing","LaneChange","FrontCutIn","FrontCutIn"];
roles=["","original_front","original_rear","target_front"];
layers=["partialField","occupancy","relativeClosing","bodyConflict"];
taskNames={'转变片段','完整演化','阶段识别'};
datasetNames={'NGSIM','HighD'};
sceneNames={'跟车','本车换道','切入｜被切入车视角','切入｜换道车视角'};
matchNames=["相近初始间距与速度","相近动作阶段"];
sideNames=["紧迫样本","普通对照"];
lineColors=[.78 .20 .15; .08 .36 .68];
carColors=[.34 1 .65; 1 .65 .19];
speedFactors=[.5 1 2];
font='Microsoft YaHei';

fig=figure('Name','V13 配对轨迹风险场播放器','NumberTitle','off', ...
    'MenuBar','none','ToolBar','none','Color',[.97 .98 .99], ...
    'Units','normalized','Position',[.035 .045 .93 .87],'Visible','off');
player=timer('ExecutionMode','fixedSpacing','BusyMode','drop','Period',C.dt,'TimerFcn',@advance);
fig.CloseRequestFcn=@(~,~)delete(fig);
fig.DeleteFcn=@cleanup;
control('text',[.04 .945 .53 .038],'V13 配对轨迹风险场播放器','',[], ...
    'HorizontalAlignment','left','FontSize',18,'FontWeight','bold');
control('text',[.60 .947 .35 .026],'道路坐标固定，两侧车辆逐帧同步回放','',[], ...
    'HorizontalAlignment','right','ForegroundColor',[.29 .35 .40]);
ui.task=control('popupmenu',[.04 .897 .126 .036],taskNames,'MatchedTask',@filter_changed,'Value',1);
ui.dataset=control('popupmenu',[.179 .897 .093 .036],datasetNames,'MatchedDataset',@filter_changed);
ui.scene=control('popupmenu',[.285 .897 .176 .036],sceneNames,'MatchedScene',@filter_changed,'Value',2);
ui.role=control('popupmenu',[.474 .897 .141 .036], ...
    {'全部交互车','原车道前车','原车道后车','目标车道前车'},'MatchedRole',@filter_changed);
paramNames={'V13 原始参数'};
if hasFit, paramNames{2}='I-80 标定参数'; end
ui.params=control('popupmenu',[.628 .897 .143 .036],paramNames,'MatchedParameters',@recalculate, ...
    'Value',1+hasFit);
ui.layer=control('popupmenu',[.784 .897 .169 .036], ...
    {'车道与轨迹','综合风险场','车辆占用','相对接近','车身冲突'},'MatchedField',@draw_frame,'Value',2);
ui.used=control('checkbox',[.81 .850 .17 .034],'仅看本次验证样本','MatchedVerified',@filter_changed, ...
    'Value',hasFit);
if ~hasFit, ui.used.Enable='off'; end

ui.prev=control('pushbutton',[.04 .850 .073 .034],'上一对','MatchedPrevious',@(~,~)change_pair(-1));
ui.order=control('edit',[.120 .850 .061 .034],'1','MatchedPairNumber',@select_number);
ui.total=control('text',[.185 .851 .068 .028],'','',[],'HorizontalAlignment','left');
ui.next=control('pushbutton',[.263 .850 .073 .034],'下一对','MatchedNext',@(~,~)change_pair(1));
ui.id=control('edit',[.349 .850 .352 .034],'','MatchedPairID',@select_id,'HorizontalAlignment','left');
control('pushbutton',[.714 .850 .084 .034],'定位编号','',@select_id);
ui.detail=control('text',[.04 .790 .758 .049],'','MatchedPairDetail',[], ...
    'HorizontalAlignment','left','ForegroundColor',[.25 .32 .38]);
ui.window=control('popupmenu',[.81 .797 .143 .034],{'事件全程','仅评估片段'},'MatchedWindow',@open_pair);

ax(1)=axes(fig,'Position',[.062 .523 .401 .241],'Tag','MatchedPositiveMap');
ax(2)=axes(fig,'Position',[.518 .523 .401 .241],'Tag','MatchedOrdinaryMap');
for mapNo=1:2
    hold(ax(mapNo),'on');
    set(ax(mapNo),'YDir','normal','FontName',font,'Color',[.84 .87 .91],'Box','off', ...
        'DataAspectRatio',[1 1 1],'Layer','top','TickDir','out', ...
        'XGrid','off','YGrid','off','XMinorGrid','off','YMinorGrid','off');
    colormap(ax(mapNo),parameters(1).plot.colorMap);
    clim(ax(mapNo),[0 1]);
end
riskColor=colorbar(ax(2),'Position',[.940 .54 .014 .207],'Visible','off');
riskColor.Label.String='当前风险场';
riskColor.Label.FontName=font;

scoreAx=axes(fig,'Position',[.067 .151 .401 .279],'Tag','MatchedPathRisk');
gapAx=axes(fig,'Position',[.541 .151 .408 .279],'Tag','MatchedClearance');
set([scoreAx,gapAx],'FontName',font,'Box','off','XGrid','on','YGrid','on');
ui.zoom=control('pushbutton',[.062 .447 .107 .033],'放大当前区域','MatchedMapZoom',@zoom_current);
ui.full=control('pushbutton',[.178 .447 .088 .033],'全程视野','MatchedMapFull',@reset_view);
ui.metric=control('popupmenu',[.774 .447 .171 .033], ...
    {'有符号车身净距','纵向净间距','纵向接近速度','横向车心距离'},'MatchedMetric',@replot);

ui.play=control('togglebutton',[.04 .066 .086 .038],'播放','MatchedPlay',@toggle_play);
ui.back=control('pushbutton',[.134 .066 .070 .038],'上一帧','',@(~,~)step_frame(-1));
ui.forward=control('pushbutton',[.211 .066 .070 .038],'下一帧','',@(~,~)step_frame(1));
ui.frame=control('slider',[.295 .069 .412 .032],'','MatchedFrame',@slider_changed, ...
    'Min',1,'Max',2,'Value',1);
ui.anchor=control('pushbutton',[.719 .066 .092 .038],'参考帧','MatchedReference',@go_reference);
ui.speed=control('popupmenu',[.823 .066 .065 .038],{'0.5×','1×','2×'},'MatchedSpeed',@change_speed,'Value',2);
ui.clock=control('text',[.900 .066 .086 .034],'','MatchedClock',[],'HorizontalAlignment','left');
control('text',[.04 .012 .93 .03], ...
    '绿车为当前视角本车，橙车为交互车。上方为固定道路坐标，车辆按实际尺寸显示。下方灰色区为评估时窗。', ...
    '',[],'HorizontalAlignment','left','ForegroundColor',[.29 .35 .40]);

rows=[]; position=1; frame=1; active=false; data=struct([]); graphics=struct([]);
clock=[]; eventTimes=[]; laneTimes=[]; windowTimes=[]; meshX=[]; meshY=[]; scoreCursor=[]; gapCursor=[];
road=[]; fullX=[]; fullY=[];
try
    if strlength(matchId)>0
        open_id(matchId);
    else
        first=find(used & M.site=="US-101" & M.task=="transition" & M.original_scene=="LaneChange",1);
        if isempty(first), filter_changed(); else, open_id(M.match_id(first)); end
    end
    fig.Visible=visibility;
catch ex
    delete(fig);
    rethrow(ex);
end

    function h=control(style,pos,value,tag,callback,varargin)
        h=uicontrol(fig,'Style',style,'Units','normalized','Position',pos, ...
            'String',value,'Tag',tag,'Callback',callback,'FontName',font,'FontSize',10,varargin{:});
        if any(strcmp(style,{'text','checkbox'})), h.BackgroundColor=fig.Color; end
    end

    function filter_changed(~,~)
        previous=[];
        if ~isempty(rows), previous=rows(position); end
        rows=filter_rows();
        i=find(ismember(rows,previous),1);
        position=max([1,i]);
        open_pair();
    end

    function selected=filter_rows()
        scene=scenes(ui.scene.Value);
        if scene=="LaneChange"
            ui.role.Enable='on';
        else
            set(ui.role,'Enable','off','Value',1);
        end
        role=roles(ui.role.Value);
        selected=find(M.task==tasks(ui.task.Value) & M.dataset==datasets(ui.dataset.Value) & ...
            M.original_scene==scene & (role=="" | M.role==role) & (used | ~ui.used.Value));
    end

    function select_id(~,~)
        key=strtrim(string(ui.id.String));
        try
            open_id(key);
        catch ex
            errordlg(ex.message,'定位配对');
        end
    end

    function open_id(key)
        j=find(M.match_id==key,1);
        assert(~isempty(j),'目录中没有配对编号 %s。',key);
        ui.task.Value=find(tasks==M.task(j));
        ui.dataset.Value=find(datasets==M.dataset(j));
        if scenes(ui.scene.Value)~=M.original_scene(j)
            ui.scene.Value=find(scenes==M.original_scene(j),1);
        end
        if ui.role.Value~=1 && roles(ui.role.Value)~=M.role(j), ui.role.Value=1; end
        if ~used(j), ui.used.Value=0; end
        rows=filter_rows();
        position=find(rows==j);
        open_pair();
    end

    function select_number(~,~)
        k=str2double(ui.order.String);
        if isfinite(k) && k==round(k) && k>=1 && k<=numel(rows)
            position=k;
            open_pair();
        else
            ui.order.String=num2str(position);
        end
    end

    function change_pair(delta)
        k=position+delta;
        if k>=1 && k<=numel(rows), position=k; open_pair(); end
    end

    function open_pair(~,~)
        pause_play();
        active=false;
        setappdata(fig,'MatchedPairKey',"");
        setappdata(fig,'MatchedPlaybackWindow',table());
        ui.total.String=sprintf('/ %d',numel(rows));
        if isempty(rows)
            for a=[ax scoreAx gapAx], cla(a); end
            riskColor.Visible='off';
            ui.detail.String='当前组合没有配对样本，可更换数据集、任务或场景。';
            ui.id.String=''; ui.order.String=''; ui.clock.String='';
            enable_controls(false);
            return
        end
        match=M(rows(position),:);
        ids=[match.positive_sample_id,match.ordinary_sample_id];
        [ok,i]=ismember(ids,S.sample_id);
        assert(all(ok),'配对目录缺少对应的样本编号。');
        pair=S(i,:);
        W=matched_v13_event_windows(archive,pair,C);
        whole=ui.window.Value==1;
        if whole
            trace=matched_v13_read_context(archive,pair,W,C);
            first=W.playback_start_tick; last=W.playback_end_tick;
        else
            trace=matched_v13_read_frames(C.dataRoot,S,pair);
            first=W.clip_start_tick; last=W.evaluation_end_tick;
        end
        offsets=(min(first-W.baseline_tick):max(last-W.baseline_tick)).';
        clock=offsets*C.dt;
        reverse=ui.scene.Value==4;
        road=matched_v13_road_layout(C,pair(1,:));
        data=[read_case(trace,pair(1,:),offsets,reverse),read_case(trace,pair(2,:),offsets,reverse)];
        eventTimes=(W{1,{'onset_tick','reference_tick','first_response_tick','recovery_tick'}}-W.baseline_tick(1))*C.dt;
        laneTimes=(W{1,{'phase_first_tick','lane_switch_tick','phase_last_tick'}}-W.baseline_tick(1))*C.dt;
        windowTimes=[0,(W.evaluation_end_tick(1)-W.baseline_tick(1))*C.dt];
        visibleNames=matchNames(1+double(match.match_level=="phase_matched"));
        note=compose("%s  %s   |   %s   |   %s   |   %s", ...
            match.site,match.recording,role_name(match.role,reverse),visibleNames,evidence_name(pair.evidence(1)));
        bounds=(last-first)*C.dt;
        timeNote=compose("左侧 %.1f s / 右侧 %.1f s",bounds(1),bounds(2));
        if ~isfinite(eventTimes(1)), timeNote=timeNote+"   |   起点未定位"; end
        if ~isfinite(eventTimes(4)), timeNote=timeNote+"   |   缓解未观测"; end
        if whole && any(W.is_clipped_before|W.is_clipped_after)
            timeNote=timeNote+"   |   窗口受原始轨迹边界限制";
        end
        if strlength(W.response_actor_ids(1))>0
            timeNote=timeNote+"   |   响应车辆 "+replace(W.response_actor_ids(1),";","、");
        end
        ui.detail.String=[note;timeNote];
        ui.id.String=match.match_id;
        ui.order.String=num2str(position);
        frame=1;
        ui.frame.Value=1;
        ui.frame.Max=max(2,numel(clock));
        ui.frame.SliderStep=[1 min(10,max(1,numel(clock)-1))]/max(1,numel(clock)-1);
        active=true;
        enable_controls(true);
        initialize_maps();
        recalculate();
        setappdata(fig,'MatchedPairKey',match.match_id);
        setappdata(fig,'MatchedPlaybackWindow',W);
        setappdata(fig,'MatchedReversedView',reverse);
        setappdata(fig,'MatchedRoadLayout',road);
    end

    function enable_controls(enabled)
        value={'off','on'};
        set([ui.prev ui.next ui.order ui.frame ui.play ui.back ui.forward ui.anchor ui.metric ui.zoom ui.full], ...
            'Enable',value{1+enabled});
        if enabled
            ui.prev.Enable=value{1+(position>1)};
            ui.next.Enable=value{1+(position<numel(rows))};
            ui.frame.Enable=value{1+(numel(clock)>1)};
        end
    end

    function initialize_maps()
        fullX=road.xLim; fullY=road.yLim;
        [meshX,meshY]=meshgrid(linspace(fullX(1),fullX(2),min(700,ceil(diff(fullX)/.4)+1)), ...
            linspace(fullY(1),fullY(2),min(180,ceil(diff(fullY)/.22)+1)));
        inside=false(size(meshX));
        for k=1:numel(road.bands)
            band=road.bands(k);
            lower=interp1(band.x(:),band.lo(:),meshX,'linear',NaN);
            upper=interp1(band.x(:),band.hi(:),meshX,'linear',NaN);
            inside=inside | (meshY>=lower & meshY<=upper);
        end
        for j=1:2
            a=ax(j);
            cla(a);
            for k=1:numel(road.bands)
                band=road.bands(k);
                x=band.x(:); lo=band.lo(:); hi=band.hi(:);
                patch(a,[x;flipud(x)],[lo;flipud(hi)],[.10 .14 .20], ...
                    'EdgeColor','none','Tag','MatchedRoadSurface');
            end
            graphics(j).map=imagesc(a,fullX,fullY,nan(size(meshX)),[0 1]);
            set(graphics(j).map,'Visible','off','AlphaData',double(inside),'AlphaDataMapping','none');
            set(a,'YDir',road.yDir,'DataAspectRatio',[1 1 1]);
            xlim(a,fullX); ylim(a,fullY);
            xlabel(a,'道路纵向坐标 (m)');
            ylabel(a,'道路横向坐标 (m)');
            road_lines(a,road.edgeLines,'-',1.15,'MatchedRoadEdge');
            road_lines(a,road.laneLines,road.laneStyle,.72,'MatchedLaneBoundary');
            for car=1:2
                c=carColors(car,:);
                graphics(j).trace(car)=plot(a,NaN,NaN,'-','Color',c,'LineWidth',1.15);
                boxTags={'MatchedEgoBody','MatchedTargetBody'};
                graphics(j).box(car)=patch(a,NaN,NaN,c,'EdgeColor',c,'LineWidth',1.65, ...
                    'FaceAlpha',.28,'Tag',boxTags{car});
                graphics(j).text(car)=text(a,NaN,NaN,'','Color',c,'FontName',font, ...
                    'FontWeight','bold','FontSize',9,'VerticalAlignment','bottom','Clipping','on', ...
                    'BackgroundColor',[.09 .14 .23],'Margin',1);
            end
        end
    end

    function zoom_current(~,~)
        centers=nan(1,2); width=26; positionsY=[];
        for j=1:2
            if ~data(j).drawable(frame), continue, end
            [x,y]=body_extents([data(j).ego(frame,:);data(j).other(frame,:)]);
            centers(j)=mean([min(x),max(x)]);
            width=max(width,max(x)-min(x)+8);
            positionsY=[positionsY;y]; %#ok<AGROW>
        end
        if isempty(positionsY), return, end
        pause_play();
        width=min(width,diff(fullX));
        centers=fillmissing(centers,'constant',mean(centers,'omitnan'));
        from=max(fullX(1),min(fullX(2)-width,centers-width/2));
        rangeY=view_limits(positionsY,3);
        rangeY=[max(rangeY(1),fullY(1)),min(rangeY(2),fullY(2))];
        if diff(rangeY)<=0, rangeY=fullY; end
        for j=1:2, set(ax(j),'XLim',from(j)+[0 width],'YLim',rangeY); end
        draw_frame();
    end

    function reset_view(~,~)
        pause_play();
        set(ax,'XLim',fullX,'YLim',fullY);
        draw_frame();
    end

    function recalculate(~,~)
        if ~active, return, end
        p=parameters(ui.params.Value);
        for j=1:2
            d=data(j);
            risk=nan(size(clock));
            if any(d.valid)
                G=matched_v13_geometry(d.ego(d.valid,:),d.other(d.valid,:),p.times,p);
                [~,validRisk]=matched_v13_sources(G,p);
                risk(d.valid)=validRisk;
            end
            data(j).score=risk;
        end
        replot();
    end

    function replot(~,~)
        if ~active, return, end
        cla(scoreAx); cla(gapAx);
        hold(scoreAx,'on'); hold(gapAx,'on');
        curves=gobjects(2,1);
        metric=ui.metric.Value;
        names={'两车车身间的有符号净距','两车沿道路方向的净间距', ...
            '两车沿道路方向的接近速度','两车车心的横向距离'};
        units={'车身净距 (m)','纵向净间距 (m)','纵向接近速度 (m/s)','横向距离 (m)'};
        for j=1:2
            curves(j)=plot(scoreAx,clock,data(j).score,'Color',lineColors(j,:), ...
                'LineWidth',1.9,'Tag','MatchedScoreCurve');
            plot(gapAx,clock,data(j).metrics(:,metric),'Color',lineColors(j,:),'LineWidth',1.9);
        end
        level=threshold(ui.params.Value);
        if isfinite(level)
            yline(scoreAx,level,':',sprintf('识别阈值 %.3f',level),'Color',[.31 .35 .39]);
        end
        plot_y=ylim(gapAx);
        if plot_y(1)<=0 && plot_y(2)>=0, yline(gapAx,0,':','Color',[.34 .38 .42]); end
        mark_times(scoreAx,laneTimes,["横移起点","跨道","横移结束"],[.27 .35 .55]);
        mark_times(gapAx,eventTimes,["收缩起点","参考帧","响应","缓解"],[.50 .29 .19]);
        scoreCursor=xline(scoreAx,clock(frame),'-','Color',[.10 .15 .22],'LineWidth',1.3);
        gapCursor=xline(gapAx,clock(frame),'-','Color',[.10 .15 .22],'LineWidth',1.3);
        limit=[clock(1),clock(end)];
        if diff(limit)<C.dt/2, limit=limit+[-C.dt C.dt]; end
        xlim(scoreAx,limit); xlim(gapAx,limit); ylim(scoreAx,[0 1.04]);
        shade_window(scoreAx); shade_window(gapAx);
        title(scoreAx,sprintf('本车未来 %.1f s 恒速路径上的风险峰值',parameters(ui.params.Value).horizon));
        title(gapAx,names{metric});
        xlabel(scoreAx,'距配对基准帧 (s)'); xlabel(gapAx,'距配对基准帧 (s)');
        ylabel(scoreAx,'风险评分'); ylabel(gapAx,units{metric});
        legend(scoreAx,curves,cellstr(sideNames),'Location','northwest','Orientation','horizontal','Box','off', ...
            'AutoUpdate','off');
        draw_frame();
    end

    function shade_window(a)
        if diff(windowTimes)==0, return, end
        y=ylim(a);
        h=patch(a,windowTimes([1 2 2 1]),y([1 1 2 2]),[.58 .66 .73], ...
            'FaceAlpha',.15,'EdgeColor','none','HitTest','off','Tag','MatchedEvaluationShade');
        uistack(h,'bottom');
        ylim(a,y);
    end

    function mark_times(a,t,names,color)
        positions={'bottom','top','middle'};
        ticks=unique(t(isfinite(t)&t>=clock(1)-1e-8&t<=clock(end)+1e-8),'stable');
        for k=1:numel(ticks)
            label=strjoin(names(abs(t-ticks(k))<1e-8)," / ");
            align='right';
            if ticks(k)>clock(end)-.18*(clock(end)-clock(1)), align='left'; end
            xline(a,ticks(k),'--',label,'Color',color,'LabelOrientation','horizontal', ...
                'LabelHorizontalAlignment',align,'LabelVerticalAlignment',positions{mod(k-1,3)+1}, ...
                'FontName',font,'FontSize',8);
        end
    end

    function draw_frame(~,~)
        if ~active, return, end
        layer=ui.layer.Value-1;
        if layer>0, riskColor.Visible='on'; else, riskColor.Visible='off'; end
        field=parameters(ui.params.Value).field;
        for j=1:2
            a=ax(j); d=data(j); g=graphics(j);
            state={d.ego,d.other};
            names=d.names+" "+string(d.ids);
            labelAlignment={'right','left'};
            canDraw=d.drawable(frame);
            x=a.XLim;
            for car=1:2
                v=state{car};
                if canDraw
                    xyz=v(frame,:);
                    p=corners(xyz);
                    set(g.box(car),'XData',p(:,1),'YData',p(:,2),'Visible','on');
                    otherX=state{3-car}(frame,1);
                    isAhead=xyz(1)>otherX || (xyz(1)==otherX && car==2);
                    labelRight=isAhead;
                    if xyz(1)<x(1)+.25*diff(x), labelRight=true; end
                    if xyz(1)>x(2)-.25*diff(x), labelRight=false; end
                    offset=2*labelRight-1;
                    if strcmp(road.yDir,'reverse')
                        labelY=[min(p(:,2))-.45,max(p(:,2))+.45];
                    else
                        labelY=[max(p(:,2))+.45,min(p(:,2))-.45];
                    end
                    verticalAlignment={'bottom','top'};
                    set(g.text(car),'Position',[xyz(1)+offset*.55,labelY(car),0], ...
                        'HorizontalAlignment',labelAlignment{1+labelRight}, ...
                        'VerticalAlignment',verticalAlignment{car}, ...
                        'String',compose("%s  %.1f m/s",names(car),d.direction*xyz(3)),'Visible','on');
                    past=(1:frame).';
                    set(g.trace(car),'XData',v(past,1),'YData',v(past,2),'Visible','on');
                else
                    set([g.box(car),g.text(car),g.trace(car)],'Visible','off');
                end
            end
            if layer>0 && d.valid(frame)
                e=d.ego(frame,:); o=d.other(frame,:);
                view=bounded_risk_field_v4(struct('ego',e,'others',o,'X',meshX,'Y',meshY),field);
                set(g.map,'CData',view.(layers(layer)),'Visible','on');
            else
                g.map.Visible='off';
            end
            if d.valid(frame)
                info=compose("风险峰值 %.4f   |   车身净距 %.2f m   |   纵向接近速度 %+.2f m/s", ...
                    d.score(frame),d.metrics(frame,1),d.metrics(frame,3));
            elseif d.observed(frame)
                info="当前帧的单向状态未就绪";
            else
                info="该时刻缺少两车共同观测";
            end
            title(a,[sideNames(j);info],'Color',lineColors(j,:),'Interpreter','none');
        end
        scoreCursor.Value=clock(frame); gapCursor.Value=clock(frame);
        ui.frame.Value=frame;
        ui.clock.String=sprintf('%+.1f s',clock(frame));
        setappdata(fig,'MatchedFrameIndex',frame);
        drawnow limitrate nocallbacks
    end

    function slider_changed(~,~)
        frame=round(ui.frame.Value);
        draw_frame();
    end

    function go_reference(~,~)
        pause_play();
        [~,frame]=min(abs(clock-eventTimes(2)));
        draw_frame();
    end

    function step_frame(delta)
        pause_play();
        frame=max(1,min(numel(clock),frame+delta));
        draw_frame();
    end

    function toggle_play(~,~)
        if ui.play.Value==0, pause_play(); return, end
        if frame==numel(clock), frame=1; draw_frame(); end
        ui.play.String='暂停';
        start(player);
    end

    function change_speed(~,~)
        playing=strcmp(player.Running,'on');
        if playing, stop(player); end
        player.Period=C.dt/speedFactors(ui.speed.Value);
        if playing, start(player); end
    end

    function advance(~,~)
        if ~isgraphics(fig) || ~active, return, end
        if frame>=numel(clock), pause_play(); return, end
        frame=frame+1;
        draw_frame();
    end

    function pause_play()
        if strcmp(player.Running,'on'), stop(player); end
        set(ui.play,'Value',0,'String','播放');
    end

    function cleanup(~,~)
        if isvalid(player)
            stop(player);
            delete(player);
        end
    end
end

function d=read_case(trace,sample,offsets,reverse)
T=sortrows(trace(trace.sample_id==sample.sample_id,:),'tick');
[ego,other,valid]=matched_v13_states(T);
ids=double([sample.ego_id sample.target_id]);
names=["本车","交互车"];
if sample.original_scene=="LaneChange", names(1)="换道车"; end
if sample.original_scene=="FrontCutIn", names=["被切入后车","换道车"]; end
if reverse
    [ego,other]=deal(other,ego);
    ids=fliplr(ids); names=fliplr(names);
end
drawable=all(isfinite([ego other]),2) & all(ego(:,6:7)>0,2) & all(other(:,6:7)>0,2);
base=find(T.tick==sample.baseline_tick,1);
assert(~isempty(base) && drawable(base),'样本缺少有效的基准帧车身状态。');
direction=double(T.ego_direction(base));
assert(ismember(direction,[-1 1]),'样本缺少有效的行驶方向。');
closing=sign(other(:,1)-ego(:,1)).*(ego(:,3)-other(:,3));
metrics=[double(T.signed_body_margin_m),double(T.longitudinal_gap_m),closing,abs(other(:,2)-ego(:,2))];
ix=double(T.tick)-sample.baseline_tick-offsets(1)+1;
assert(numel(ix)==numel(unique(ix)) && all(ix>=1 & ix<=numel(offsets)), ...
    '车对观测超出了同步回放时间。');
d=struct('ego',nan(numel(offsets),7),'other',nan(numel(offsets),7), ...
    'valid',false(size(offsets)),'drawable',false(size(offsets)), ...
    'observed',false(size(offsets)),'direction',direction,'ids',ids,'names',names, ...
    'metrics',nan(numel(offsets),size(metrics,2)));
d.ego(ix,:)=ego; d.other(ix,:)=other;
d.valid(ix)=valid&drawable; d.drawable(ix)=drawable; d.observed(ix)=true;
d.metrics(ix,:)=metrics;
end

function road_lines(a,L,style,width,tag)
if isempty(L), return, end
x=cell(numel(L),1); y=x;
for k=1:numel(L)
    x{k}=[L(k).x(:);NaN]; y{k}=[L(k).y(:);NaN];
end
line(a,vertcat(x{:}),vertcat(y{:}),'LineStyle',style,'Color',[.93 .94 .96], ...
    'LineWidth',width,'Tag',tag);
end

function xy=corners(v)
h=[-1 -1; 1 -1; 1 1; -1 1].*(v(6:7)/2);
c=cos(v(5)); s=sin(v(5));
xy=h*[c s;-s c]+v(1:2);
end

function [x,y]=body_extents(A)
% 计算有航向角的真实车身在道路坐标中的包络。
c=abs(cos(A(:,5))); s=abs(sin(A(:,5)));
rx=(c.*A(:,6)+s.*A(:,7))/2;
ry=(s.*A(:,6)+c.*A(:,7))/2;
x=[A(:,1)-rx;A(:,1)+rx];
y=[A(:,2)-ry;A(:,2)+ry];
end

function lim=view_limits(x,padding)
x=x(isfinite(x));
lim=[floor(min(x)-padding),ceil(max(x)+padding)];
end

function display=evidence_name(value)
switch value
    case "geometry", display="车身冲突几何证据";
    case {"response","response_only"}, display="避险响应证据";
    case "geometry_and_response", display="几何与响应证据";
    otherwise, display=value;
end
end

function label=role_name(role,reverse)
switch role
    case "preceding_vehicle", label="同车道前车";
    case "incoming_vehicle"
        if reverse, label="目标车道后车"; else, label="切入车辆（从目标车道后车观察）"; end
    case "original_front", label="原车道前车";
    case "original_rear", label="原车道后车";
    case "target_front", label="目标车道前车";
    otherwise, label=role;
end
end

function root=latest_run(base)
root="";
f=dir(fullfile(base,'*','run_summary.json'));
[~,order]=sort([f.datenum],'descend');
for k=order
    if isfile(fullfile(f(k).folder,'fit_parameters.mat'))
        root=string(f(k).folder);
        return
    end
end
end
