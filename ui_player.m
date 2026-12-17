function f=ui_player(pairId,T,I,C,visibility)
% 标准数据的通用播放器；道路坐标固定，车辆按真实尺寸运动。
root=startup_urgent_project();
if nargin<4||isempty(C),C=ui_config();end
if nargin<2||isempty(T),[T,I]=ui_load_data(fullfile(root,'data','demo_tracks.csv'),fullfile(root,'data','demo_pairs.csv'));end
if nargin<1||isempty(pairId),pairId='US101_CF_urgent';end
if nargin<5,visibility='on';end
one=I(I.pair_id==string(pairId),:);assert(height(one)==1,'请选择唯一pair_id。');
[F,~]=ui_score_catalog(T,one,C);V=ui_pair_rows(T,one);
fields={'x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m'};
E=V{:,strcat('ego_',fields)};O=V{:,strcat('target_',fields)};
positions=[E(:,1:2);O(:,1:2);E(:,1:2)+C.theta(1)*E(:,3:4);O(:,1:2)+C.theta(1)*O(:,3:4)];
lo=min(positions,[],1)-6;hi=max(positions,[],1)+6;
[X,Y]=meshgrid(linspace(lo(1),hi(1),100),linspace(lo(2),hi(2),65));
P=demo_v13_three_primitives('parameters');P.horizon=C.theta(1);P.weights=C.theta(2:4);
P.closingCenter=C.theta(5);P.lateralBuffer=C.theta(6);P.closingRange=C.theta(7);
P.clearanceReference=C.theta(8);P.clearanceFar=C.theta(9);P.clearanceScale=C.theta(10);
f=figure('Visible',visibility,'Color','w','Name','真实车对风险场回放','Position',[80 80 1200 720]);
a=axes(f,'Position',[.06 .29 .61 .65]);b=axes(f,'Position',[.76 .59 .21 .32]);c=axes(f,'Position',[.76 .16 .21 .30]);
hold(b,'on');plot(b,F.time_s,F.model_score,'-','LineWidth',1.5);plot(b,F.time_s,F.current_field,'--');
yline(b,C.threshold,':');ylim(b,[0 1.02]);grid(b,'on');xlabel(b,'t (s)');ylabel(b,'Score');
legend(b,{'Path peak S','Current field','Frozen threshold'},'Location','best','FontSize',8);
cursorB=xline(b,F.time_s(1),'k-','HandleVisibility','off');
hold(c,'on');plot(c,F.time_s,F.clearance_m,'-');grid(c,'on');xlabel(c,'t (s)');ylabel(c,'Current body gap (m)');
cursorC=xline(c,F.time_s(1),'k-','HandleVisibility','off');
slider=uicontrol(f,'Style','slider','Units','normalized','Position',[.08 .12 .54 .04], ...
    'Min',1,'Max',max(2,height(F)),'Value',1,'Callback',@(~,~)refresh());
menu=uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.08 .04 .22 .04], ...
    'String',{'Current plane','Forecast peak plane'},'Value',2,'Callback',@(~,~)refresh());
uicontrol(f,'Style','pushbutton','Units','normalized','Position',[.35 .04 .15 .04], ...
    'String','Play / pause','Callback',@playpause);
clock=timer('ExecutionMode','fixedSpacing','Period',.15,'BusyMode','drop','TimerFcn',@advance);
set(f,'CloseRequestFcn',@finish);setappdata(f,'uiSlider',slider);setappdata(f,'uiRefreshFcn',@refresh);
refresh();
    function refresh()
        k=min(height(F),max(1,round(get(slider,'Value'))));set(slider,'Value',k);cla(a);hold(a,'on');
        set(cursorB,'Value',F.time_s(k));set(cursorC,'Value',F.time_s(k));
        if ~F.scorable(k),title(a,'Missing / quality-excluded state');return;end
        tau=0;if get(menu,'Value')==2,tau=F.tau_star_s(k);end
        R=demo_v13_three_primitives('evaluate',E(k,:),O(k,:),P,X,Y,tau);
        imagesc(a,X(1,:),Y(:,1),R.plane.fields.combined);set(a,'YDir','normal');clim(a,[0 1]);
        colormap(a,parula(256));if isempty(findall(f,'Type','ColorBar')),colorbar(a);end
        plot(a,E(:,1),E(:,2),'--','Color',[.1 .75 .8]);plot(a,O(:,1),O(:,2),'--','Color',[.9 .5 .05]);
        if isfield(C,'laneMarkings_m')
            for y=reshape(C.laneMarkings_m,1,[]),yline(a,y,'w--');end
        end
        body(a,R.plane.ego,[0 .8 .85],'EGO');body(a,R.plane.other,[1 .75 .05],'TARGET');
        plot(a,R.plane.ego(1),R.plane.ego(2),'ko','MarkerFaceColor','k');
        xlim(a,[lo(1) hi(1)]);ylim(a,[lo(2) hi(2)]);daspect(a,[1 1 1]);
        title(a,sprintf('%s | observed t=%.2f s | forecast tau=%.1f s | S=%.3f | quality flag=%d', ...
            char(pairId),F.time_s(k),tau,F.model_score(k),F.reverse_motion_flag(k)),'Interpreter','none');
        xlabel(a,'World x (m)');ylabel(a,'World y (m)');drawnow limitrate;
    end
    function advance(~,~)
        if ~isgraphics(f),return;end
        k=round(get(slider,'Value'))+1;if k>height(F),stop(clock);k=1;end
        set(slider,'Value',k);refresh();
    end
    function playpause(~,~)
        if strcmp(clock.Running,'on'),stop(clock);else,start(clock);end
    end
    function finish(~,~)
        if isvalid(clock),stop(clock);delete(clock);end
        delete(f);
    end
end

function body(ax,z,color,label)
h=[cos(z(5)),sin(z(5))];n=[-h(2),h(1)];
v=z(1:2)+[-1 -1;1 -1;1 1;-1 1].*[z(6)/2 z(7)/2]*[h;n];
patch(ax,v(:,1),v(:,2),color,'EdgeColor','k','FaceAlpha',.8,'LineWidth',1.3);
text(ax,z(1),z(2),label,'HorizontalAlignment','center','FontSize',8);
end
