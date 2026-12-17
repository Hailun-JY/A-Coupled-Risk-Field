function varargout=demo_v13_real_event_fields(mode,userOptions)
% DEMO_V13_REAL_EVENT_FIELDS  真实紧急交互：形成、加剧与缓解的风险场。
% MATLAB R2022b，基础MATLAB。先解压整个目录，再运行：
%   demo_v13_real_event_fields             % 一例：综合场+三个基元+实际时序
%   demo_v13_real_event_fields('all')      % 所有缓存案例及综合场总览
%   demo_v13_real_event_fields('overview') % 紧凑总览，适合正文
%   demo_v13_real_event_fields('player')   % 播放、滑块、当前/预测峰值平面
%   C=demo_v13_real_event_fields('config');
%   C.caseId='US101_LC'; C.plane='current'; C.exportOnRun=false;
%   [fig,D]=demo_v13_real_event_fields('paper',C);
%
% 接入原始验证数据、按既有索引补充NGSIM/HighD案例：
%   C=demo_v13_real_event_fields('config');
%   C.resultRoot='.../run_20261201_paired'; % 含selected_samples.csv
%   C.dataRoot='.../validation_samples_20261201T043323Z';
%   C.highdMetaRoot='.../HighD';           % 可选：官方recordingMeta目录
%   I=demo_v13_real_event_fields('build',C);
%   C.sourceDir=C.cacheDir; C.caseId='';
%   demo_v13_real_event_fields('all',C);
%
% 图的含义：列=实际观测时间t的阶段；行=F/O/C/B。默认同一列均在该帧
% 的共同tau*(t)预测平面上，原点只平移到本车预测中心，不旋转。
% 不能将tau*当成真实时间；不能分别取三个分量的峰值后相加。
% 形成/证据/恢复来自已有事件标签，绝不依据模型得分重新标注阶段。
% 完整演化默认第三列取评分峰值，只作展示锚点；识别片段仍取证据帧。
% 恢复时仍可能有残余风险。缺少阶段时保留空面板，不补轨迹或虚构缓解。
% B在此称车身冲突/预测净距基元，对应原内核bodyClearance。

if nargin<1 || isempty(mode), mode='paper'; end
if nargin<2, userOptions=struct(); end
if isstruct(mode), userOptions=mode; mode='paper'; end
C=options(userOptions);
addpath(fileparts(mfilename('fullpath'))); addpath(fullfile(C.root,'vendor'));
if strcmpi(mode,'config'), varargout{1}=C; return; end
if strcmpi(mode,'build'), varargout{1}=build_v13_real_event_cache(C); return; end
io=detectImportOptions(fullfile(C.sourceDir,'case_index.csv'),'TextType','string');
io=setvartype(io,{'case_id','dataset','site','recording','scene','role','task','match_id','file'},'string');
I=readtable(fullfile(C.sourceDir,'case_index.csv'),io);
assert(~isempty(I),'当前缓存没有可用案例。');
if any(strcmpi(mode,{'all','overview'}))
    D=cell(height(I),1); figs={};
    for k=1:height(I)
        D{k}=calculate(I(k,:),C);
        if strcmpi(mode,'all')
            f=draw_paper(D{k}); figs{end+1}=f; %#ok<AGROW>
            if C.exportOnRun, export_result(f,D{k},C,string(I.case_id(k))); end
        end
    end
    cohort=strings(numel(D),1);
    for k=1:numel(D)
        if D{k}.meta.dataset=="highd", cohort(k)="HighD";
        else, cohort(k)=D{k}.meta.site; end
    end
    groups=unique(cohort,'stable');
    for g=1:numel(groups)
        subset=D(cohort==groups(g)); f=draw_overview(subset,C); figs{end+1}=f; %#ok<AGROW>
        if C.exportOnRun, export_result(f,subset,C,"Overview_"+replace(groups(g),'-','')); end
    end
    if nargout>0, varargout{1}=figs; end
    if nargout>1, varargout{2}=D; end
    return;
end
if strlength(string(C.caseId))==0, row=1;
else, row=find(I.case_id==string(C.caseId)); end
assert(isscalar(row),'caseId不存在或不唯一，请查看source_data/case_index.csv。');
D=calculate(I(row,:),C);
switch lower(char(mode))
    case 'data'
        varargout{1}=D;
    case 'selftest'
        varargout{1}=check_data(D);
    case {'paper','figure'}
        f=draw_paper(D);
        if C.exportOnRun, export_result(f,D,C,D.meta.case_id); end
        if nargout>0, varargout{1}=f; end
        if nargout>1, varargout{2}=D; end
    case 'player'
        f=player(D);
        if nargout>0, varargout{1}=f; end
    otherwise
        error('V13Event:Mode','可用paper、all、overview、player、config、data、build、selftest。');
end
end

%% ============================ 配置 ===============================
function C=options(user)
C.root=fileparts(mfilename('fullpath'));
C.sourceDir=fullfile(C.root,'source_data'); C.cacheDir=fullfile(C.root,'local_event_cache');
C.resultRoot=''; C.dataRoot=''; C.highdMetaRoot='';
C.caseId=''; C.plane='peak';              % peak / current / fixed
C.fixedTau=1.2; C.criticalAnchor='scorePeak'; % evidence / scorePeak
C.parameters=demo_v13_three_primitives('parameters'); % 冻结I-80配置，与原验证一致
C.threshold=.730756018007827;
C.fontName=choose_font(); 
C.fontSize=10.5;
C.figureSizeCm=[24,17.5]; C.gridSize=[150,60];
C.minViewSpan=[26,8]; C.viewPadding=1.1;
C.lowValueFade=.18; C.roadColor=[.90,.92,.93];
C.showRoad=true; C.showSpeed=false; C.showControl=true;
C.exportOnRun=true; C.exportDPI=300; C.visible='on';
C.outputDir=fullfile(C.root,'real_event_output');
C.scoreTolerance=3e-5;
assert(isstruct(user)&&isscalar(user),'配置必须为标量结构体。');
keys=fieldnames(user);
for k=1:numel(keys)
    assert(isfield(C,keys{k}),'未知配置字段：%s',keys{k}); C.(keys{k})=user.(keys{k});
end
assert(any(strcmpi(C.plane,{'peak','current','fixed'})),'plane须为peak/current/fixed。');
assert(any(strcmpi(C.criticalAnchor,{'evidence','scorePeak'})),'criticalAnchor须为evidence/scorePeak。');
validateattributes(C.gridSize,{'numeric'},{'vector','numel',2,'integer','>=',20});
validateattributes(C.figureSizeCm,{'numeric'},{'vector','numel',2,'positive','finite'});
C.figureSizeCm=C.figureSizeCm(:).';
validateattributes(C.lowValueFade,{'numeric'},{'scalar','positive','<=',1});
validateattributes(C.fixedTau,{'numeric'},{'scalar','nonnegative','<=',C.parameters.horizon});
end

function name=choose_font()
name='Arial'; have=listfonts;
for s={'Helvetica','Microsoft YaHei','SimHei','Noto Sans CJK SC','Noto Sans CJK JP','Arial'}
    if any(strcmpi(have,s{1})), name=s{1}; return; end
end
end

%% ============== 真实状态逐帧复算，不改事件与阶段标签 ==============
function D=calculate(meta,C)
T=readtable(fullfile(C.sourceDir,meta.file),'TextType','string');
T=sortrows(T,{'label','tick'}); A=T(T.label==1,:); B=T(T.label==0,:);
assert(~isempty(A),'案例缺少紧急段。');
D=series(A,C); D.options=C; D.meta=meta;
D.control=[]; if ~isempty(B), D.control=series(B,C); end
D.onsetTick=double(A.onset_tick(1)); D.referenceTick=double(A.reference_tick(1));
D.recoveryTick=double(A.recovery_tick(1)); D.baselineTick=double(A.baseline_tick(1));
D.anchorTicks=[D.baselineTick,D.onsetTick,D.referenceTick,D.recoveryTick];
D.phaseNames={'Baseline','Onset','Critical evidence','Relief'};
if strcmpi(C.criticalAnchor,'scorePeak') && meta.task=="evolution"
    D.anchorTicks(3)=D.tick(D.peakIndex); D.phaseNames{3}='Path score peak';
end
D.phaseIndex=nan(1,4);
for k=1:4
    j=find(D.tick==D.anchorTicks(k),1);
    if ~isempty(j)&&D.valid(j), D.phaseIndex(k)=j; end
end
% 同一案例所有快照使用统一视窗；包括当前与预测构型，以支持播放器切换。
V=[];
for j=find(D.valid).'
    for tau=[0,D.tauStar(j)]
        origin=D.E(j,1:2)+tau*D.E(j,3:4);
        e=D.E(j,:); o=D.O(j,:); e(1:2)=e(1:2)+tau*e(3:4)-origin;
        o(1:2)=o(1:2)+tau*o(3:4)-origin;
        V=[V;corners(e);corners(o)]; %#ok<AGROW>
    end
end
lo=min(V,[],1)-C.viewPadding; hi=max(V,[],1)+C.viewPadding;
mid=(lo+hi)/2; span=max(hi-lo,C.minViewSpan);
D.xRange=mid(1)+[-.5,.5]*span(1); D.yRange=mid(2)+[-.5,.5]*span(2);
D.road=load_road(meta,C);
D.snapshots=cell(1,4);
for k=1:4
    if isfinite(D.phaseIndex(k)), D.snapshots{k}=snapshot(D,D.phaseIndex(k),C.plane); end
end
check_data(D);
end

function D=series(T,C)
assert(numel(unique(T.sample_id))==1,'每侧必须保持同一车对样本。');
assert(numel(unique(T.tick))==height(T),'样本存在重复tick。');
b=double(T.baseline_tick(1)); ticks=(min(T.tick):max(T.tick)).';
n=numel(ticks); ix=double(T.tick-ticks(1)+1);
D.tick=ticks; D.time=(ticks-b)*.1;
D.E=nan(n,7); D.O=nan(n,7); D.valid=false(n,1);
cols=["x_causal","y_causal","vx_causal","vy_causal","heading_causal","length","width"];
E=double(T{:,"ego_"+cols}); O=double(T{:,"target_"+cols});
ok=logical(T.ego_causal_ready)&logical(T.target_causal_ready)& ...
    all(isfinite(E),2)&all(isfinite(O),2)&all(E(:,6:7)>0,2)&all(O(:,6:7)>0,2);
D.E(ix,:)=E; D.O(ix,:)=O; D.valid(ix)=ok;
D.score=nan(n,1); D.tauStar=nan(n,1); D.currentF=nan(n,1);
D.peakSources=nan(n,3); D.currentSources=nan(n,3);
D.clearance=nan(n,1); D.closing=nan(n,1);
for j=find(D.valid).'
    R=demo_v13_three_primitives('evaluate',D.E(j,:),D.O(j,:),C.parameters,[],[],0);
    D.score(j)=R.score; D.tauStar(j)=R.tauStar;
    D.currentF(j)=R.forecast.F(1); D.peakSources(j,:)=R.peakSources;
    D.currentSources(j,:)=R.currentSources;
    D.clearance(j)=R.forecast.clearance(1); D.closing(j)=R.forecast.closingSpeed(1);
end
D.archivedScore=nan(n,1);
if ismember('tuned_score',T.Properties.VariableNames), D.archivedScore(ix)=double(T.tuned_score); end
delta=abs(D.score-D.archivedScore); finite=isfinite(delta);
D.maxArchiveScoreError=NaN;
if any(finite)
    D.maxArchiveScoreError=max(delta(finite));
    if D.maxArchiveScoreError>C.scoreTolerance
        warning('V13Event:ScoreDifference','复算与归档评分差%.3g，请核对冻结参数和输入精度。',D.maxArchiveScoreError);
    end
end
use=find(D.valid&D.time>=0); assert(~isempty(use),'基准后没有同步有效帧。');
[~,k]=max(D.score(use)); D.peakIndex=use(k);
end

function s=snapshot(D,j,plane)
C=D.options; tau=0;
if strcmpi(plane,'peak'), tau=D.tauStar(j);
elseif strcmpi(plane,'fixed'), tau=C.fixedTau; end
origin=D.E(j,1:2)+tau*D.E(j,3:4);
x=linspace(D.xRange(1),D.xRange(2),C.gridSize(1));
y=linspace(D.yRange(1),D.yRange(2),C.gridSize(2)); [X,Y]=meshgrid(x,y);
R=demo_v13_three_primitives('evaluate',D.E(j,:),D.O(j,:),C.parameters,X+origin(1),Y+origin(2),tau);
s=struct('x',x,'y',y,'origin',origin,'R',R,'tau',tau,'time',D.time(j), ...
    'score',D.score(j),'atQuery',[R.plane.atEgo.combined,R.plane.atEgo.occupancy, ...
    R.plane.atEgo.closing,R.plane.atEgo.bodyClearance]);
if strcmpi(plane,'peak'), assert(abs(s.atQuery(1)-s.score)<1e-10); end
end

%% ==================== 论文图：阶段×风险分量 ======================
function f=draw_paper(D)
C=D.options; f=make_figure(C,[char(D.meta.case_id),' | 真实紧急交互风险场']);
heading(f,.955,sprintf('%s｜%s｜%s',char(D.meta.site),scene_name(D.meta.scene),role_name(D.meta.role)),C,13,true);
heading(f,.914,['列为实际观测阶段；同列四场共用',plane_name(C), ...
    '。黑点为本车预测中心，色标固定[0,1]。'],C,C.fontSize-1,false);
labels={'Total F','Occupancy O','Closing C','Clearance B'};
for k=1:4
    x=.112+(k-1)*.201;
    if isfinite(D.phaseIndex(k))
        s=D.snapshots{k};
        txt=sprintf('%s\nt = %.1f s | tau = %.1f s\nS(t) = %.4f',D.phaseNames{k},s.time,s.tau,s.score);
    else
        txt=sprintf('%s\n未定位或未观测',D.phaseNames{k});
    end
    annotation(f,'textbox',[x-.012,.797,.194,.081],'String',txt,'EdgeColor','none', ...
        'FontName',C.fontName,'FontSize',C.fontSize-1,'HorizontalAlignment','center','Interpreter','none');
end
h=min(.080,.182*C.figureSizeCm(1)/C.figureSizeCm(2)*diff(D.yRange)/diff(D.xRange));
for r=1:4
    y=.774-(r-1)*.112-h;
    annotation(f,'textbox',[.004,y,.082,h],'String',labels{r},'EdgeColor','none', ...
        'FontName',C.fontName,'FontSize',C.fontSize-1,'FontWeight','bold', ...
        'HorizontalAlignment','center','VerticalAlignment','middle','Interpreter','none');
    for k=1:4
        pos=[.112+(k-1)*.201,y,.182,h];
        a=axes('Parent',f,'Position',pos);
        draw_panel(a,D,D.snapshots{k},r,r==4,k==1);
    end
end
old=a.Position; cb=colorbar(a,'eastoutside');
cb.Position=[.939,.774-3*.112-h,.010,3*.112+h];
cb.Ticks=[0,.5,1]; cb.FontName=C.fontName; cb.FontSize=C.fontSize-2;
cb.Label.String='Value of the F[0,1]'; cb.Label.FontName=C.fontName;
a.Position=old;
plot_score(axes('Parent',f,'Position',[.090,.125,.252,.160]),D,true);
plot_sources(axes('Parent',f,'Position',[.411,.125,.245,.160]),D);
plot_motion(axes('Parent',f,'Position',[.724,.125,.225,.160]),D);
heading(f,.035,['形成/恢复来自轨迹证据；第三列峰值只用于可视化。灰竖线为形成、首次证据和恢复，黑星为评分峰值。', ...
    '恢复可有残余风险，场值非碰撞概率。'],C,C.fontSize-2,false);
setappdata(f,'RealEventData',D); drawnow;
end

function f=draw_overview(A,C)
C.figureSizeCm=[27,max(10,4.1*numel(A)+2.4)];
f=make_figure(C,'真实紧急交互：综合风险场总览');
heading(f,.963,'真实紧急交互的形成与缓解：空间风险场及评分',C,13,true);
heading(f,.919,['同列为独立定位的阶段；',plane_name(C),'；青车e、黄车o；无该阶段则留空。'],C,C.fontSize-1,false);
pitch=.76/numel(A); h=min(.11,.142*C.figureSizeCm(1)/C.figureSizeCm(2)*.40);
for j=1:numel(A)
    D=A{j}; y=.825-(j-1)*pitch-h;
    annotation(f,'textbox',[.002,y,.094,h], ...
        'String',sprintf('%s\n%s',char(D.meta.site),scene_name(D.meta.scene)), ...
        'FontName',C.fontName,'FontSize',C.fontSize-1,'EdgeColor','none', ...
        'HorizontalAlignment','center','VerticalAlignment','middle','Interpreter','none');
    for k=1:4
        a=axes('Parent',f,'Position',[.105+(k-1)*.174,y,.153,h]);
        draw_panel(a,D,D.snapshots{k},1,true,k==1);
        mapAxis=a;
        if ~isempty(D.snapshots{k})
            s=D.snapshots{k}; title(a,sprintf('%s | t=%.1f s\nS=%.4f, tau=%.1f s', ...
                D.phaseNames{k},s.time,s.score,s.tau),'Interpreter','none','FontSize',C.fontSize-2);
        else, title(a,D.phaseNames{k},'FontSize',C.fontSize-2,'Interpreter','none'); end
    end
    a=axes('Parent',f,'Position',[.823,y-.012,.151,max(h+.024,.10)]);
    plot_score(a,D,false);
end
old=mapAxis.Position; cb=colorbar(mapAxis,'southoutside');
cb.Position=[.35,.066,.27,.012]; cb.Ticks=[0,.5,1];
cb.FontName=C.fontName; cb.FontSize=C.fontSize-2; mapAxis.Position=old;
heading(f,.027,'总览用于说明过程，三基元解释见每例详细图；不据此计算新增识别性能。',C,C.fontSize-1,false);
drawnow;
end

function draw_panel(a,D,s,r,showX,showY)
C=D.options;
set(a,'FontName',C.fontName,'FontSize',C.fontSize-2,'Box','on','LineWidth',.6,'Layer','top', ...
    'XTickMode','auto','YTickMode','auto','XTickLabelMode','auto','YTickLabelMode','auto', ...
    'CLim',[0,1],'CLimMode','manual');
colormap(a,display_map(C)); % 缺失阶段面板也保留统一色谱，供共用色标使用
if isempty(s)
    set(a,'Color',[.96,.96,.96],'XTick',[],'YTick',[]);
    text(a,.5,.5,'该阶段不可用','Units','normalized','HorizontalAlignment','center', ...
        'FontName',C.fontName,'FontSize',C.fontSize-1,'Color',[.48,.48,.48]); return;
end
hold(a,'on'); names={'combined','occupancy','closing','bodyClearance'};
imagesc(a,s.x,s.y,s.R.plane.fields.(names{r}));
set(a,'YDir','normal','CLim',[0,1],'CLimMode','manual','Color',C.roadColor);
colormap(a,display_map(C));
if C.showRoad && ~isempty(D.road)
    draw_lines(a,D.road.edgeLines,s.origin,'-',1.1);
    draw_lines(a,D.road.laneLines,s.origin,D.road.laneStyle,.7);
    set(a,'YDir',D.road.yDir);
end
body(a,s.R.plane.ego,s.origin,[0,.86,.94],'ego',C);
body(a,s.R.plane.other,s.origin,[.99,.82,.05],'tar',C);
if s.R.plane.geometry.overlap
    % 仅补显被遮住的本车外轮廓；车身几何不变，也不代表实测碰撞。
    V=corners(s.R.plane.ego)-s.origin; V=[V;V(1,:)];
    plot(a,V(:,1),V(:,2),'--','Color',[0,.57,.64],'LineWidth',1.0);
end
plot(a,0,0,'ko','MarkerFaceColor','k','MarkerEdgeColor','w','MarkerSize',3.2,'LineWidth',.5);
axis(a,'equal'); xlim(a,D.xRange); ylim(a,D.yRange);
if showX, xlabel(a,'\it x \rm (m)','FontSize',C.fontSize-2); else, set(a,'XTickLabel',[]); end
if showY, ylabel(a,'\it y \rm  (m)','FontSize',C.fontSize-2); else, set(a,'YTickLabel',[]); end
fmt='q: %.3f'; if r==1, fmt='q: %.4f'; end
text(a,.98,.04,sprintf(fmt,s.atQuery(r)),'Units','normalized','HorizontalAlignment','right', ...
    'FontSize',C.fontSize-2.5,'BackgroundColor','w','Margin',.2,'Interpreter','none');
hold(a,'off');
end

function plot_score(a,D,detailed)
C=D.options; hold(a,'on'); curve=gobjects(0,1); names={};
curve(end+1)=plot(a,D.time,D.score,'Color',[.78,.25,.14],'LineWidth',1.6); names{end+1}='Critical S(t)';
if C.showControl && ~isempty(D.control)
    curve(end+1)=plot(a,D.control.time,D.control.score,'--','Color',[.15,.39,.64],'LineWidth',1.05); names{end+1}='Ordinary';
end
yline(a,C.threshold,':','Color',[.35,.35,.35],'HandleVisibility','off');
if detailed
    curve(end+1)=plot(a,D.time,D.currentF,'-.','Color',[.5,.5,.5],'LineWidth',.8); names{end+1}='Current center F(t,0)';
end
plot(a,D.time(D.peakIndex),D.score(D.peakIndex),'kp','MarkerFaceColor','k','MarkerSize',5,'HandleVisibility','off');
mark_times(a,D);
set(a,'FontName',C.fontName,'FontSize',C.fontSize-2,'Box','on','XGrid','on','YGrid','on');
xlim(a,D.time([1,end])); ylim(a,[0,1.06]); xlabel(a,'Time t (s)'); ylabel(a,'Score');
legend(a,curve,names,'Location','best','Box','off','FontSize',C.fontSize-3);
if detailed, title(a,'Observed score and residual constraints','FontSize',C.fontSize-1,'Interpreter','none'); end
hold(a,'off');
end

function plot_sources(a,D)
C=D.options; hold(a,'on'); colors=[38,101,143;201,82,53;128,89,156]/255;
for k=1:3, plot(a,D.time,D.peakSources(:,k),'Color',colors(k,:),'LineWidth',1.25); end
mark_times(a,D); ylim(a,[0,1]); xlim(a,D.time([1,end])); grid(a,'on');
set(a,'FontName',C.fontName,'FontSize',C.fontSize-2,'Box','on');
xlabel(a,'Time t (s)'); ylabel(a,'Raw primitive');
title(a,'At \tau*(t): three primitives','FontSize',C.fontSize-1,'Interpreter','none');
legend(a,{'O*','C*','B*'},'Location','best','Box','off','FontSize',C.fontSize-3); hold(a,'off');
end

function plot_motion(a,D)
C=D.options;
yyaxis(a,'left'); plot(a,D.time,D.clearance,'Color',[.35,.25,.45],'LineWidth',1.25); ylabel(a,'Clearance d (m)');
yyaxis(a,'right'); plot(a,D.time,D.closing,'Color',[.80,.36,.14],'LineWidth',1.1); ylabel(a,'Closing c (m/s)');
mark_times(a,D); xlim(a,D.time([1,end])); grid(a,'on');
set(a,'FontName',C.fontName,'FontSize',C.fontSize-2,'Box','on'); xlabel(a,'Time t (s)');
title(a,'Current-motion interpretation','FontSize',C.fontSize-1,'Interpreter','none');
end

function mark_times(a,D)
for tick=[D.onsetTick,D.referenceTick,D.recoveryTick]
    if isfinite(tick), xline(a,(tick-D.baselineTick)*.1,':','Color',[.67,.67,.67],'HandleVisibility','off'); end
end
end

%% ==================== 四场同步播放器 ============================
function f=player(D)
C=D.options; C.figureSizeCm=[26,13.5]; f=make_figure(C,'真实交互四场同步播放器');
idx=1; running=false; plane=C.plane;
head=annotation(f,'textbox',[.04,.91,.91,.06],'EdgeColor','none','FontName',C.fontName,'FontSize',12,'Interpreter','none');
axes4=gobjects(1,4); labels={'F 综合场','O 占用','C 接近','B 冲突/净距'};
for k=1:4, axes4(k)=axes('Parent',f,'Position',[.060+(k-1)*.235,.525,.194,.235]); end
a1=axes('Parent',f,'Position',[.07,.16,.40,.22]); plot_score(a1,D,true);
a2=axes('Parent',f,'Position',[.56,.16,.39,.22]); plot_sources(a2,D);
hold(a1,'on'); cursor=xline(a1,D.time(1),'-k'); hold(a1,'off');
button=uicontrol(f,'Style','togglebutton','Units','normalized','Position',[.035,.045,.10,.05], ...
    'String','播放','Callback',@toggle,'FontName',C.fontName);
slider=uicontrol(f,'Style','slider','Units','normalized','Position',[.16,.048,.53,.04], ...
    'Min',1,'Max',numel(D.time),'Value',1,'SliderStep',[1,5]/max(1,numel(D.time)-1),'Callback',@slide);
uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.72,.045,.23,.05], ...
    'String',{'预测峰值平面','当前观测平面','固定预测时距'}, ...
    'Value',find(strcmp(plane,{'peak','current','fixed'})), ...
    'FontName',C.fontName,'Callback',@change_plane);
clock=timer('ExecutionMode','fixedSpacing','Period',.15,'BusyMode','drop','TimerFcn',@advance);
for k=1:4
    enabled='on'; if ~isfinite(D.phaseIndex(k)), enabled='off'; end
    uicontrol(f,'Style','pushbutton','Units','normalized','Position',[.060+(k-1)*.235,.83,.194,.043], ...
        'String',D.phaseNames{k},'Enable',enabled,'FontName',C.fontName,'Callback',@(~,~)go_stage(k));
end
f.DeleteFcn=@cleanup; redraw();
old=axes4(4).Position; cb=colorbar(axes4(4),'eastoutside');
cb.Position=[.969,.525,.008,.235]; cb.Ticks=[0,.5,1]; cb.FontSize=C.fontSize-2;
axes4(4).Position=old;
    function redraw()
        if D.valid(idx), s=snapshot(D,idx,plane); else, s=[]; end
        for z=1:4
            cla(axes4(z)); draw_panel(axes4(z),D,s,z,true,z==1);
            title(axes4(z),labels{z},'FontName',C.fontName,'Interpreter','none','FontSize',C.fontSize);
        end
        if isempty(s), msg='同步状态缺失，不插值';
        else, msg=sprintf('tau=%.1f s | S(t)=%.3f',s.tau,s.score); end
        head.String=sprintf('%s | %s | 实际t=%.1f s | %s',char(D.meta.site),scene_name(D.meta.scene),D.time(idx),msg);
        slider.Value=idx; cursor.Value=D.time(idx); drawnow limitrate;
    end
    function toggle(~,~)
        running=logical(button.Value);
        if running
            if idx==numel(D.time), idx=1; end
            button.String='暂停'; start(clock);
        else, stop(clock); button.String='播放'; end
    end
    function slide(~,~), idx=round(slider.Value); redraw(); end
    function go_stage(k)
        stop(clock); running=false; button.Value=0; button.String='播放';
        idx=D.phaseIndex(k); redraw();
    end
    function change_plane(src,~)
        names={'peak','current','fixed'}; plane=names{src.Value}; redraw();
    end
    function advance(~,~)
        if ~isgraphics(f), return; end
        if idx>=numel(D.time), stop(clock); button.Value=0; button.String='播放'; running=false; return; end
        idx=idx+1; redraw();
    end
    function cleanup(~,~)
        if isvalid(clock), stop(clock); delete(clock); end
    end
end

%% ==================== 风格、道路与几何 ===========================
function f=make_figure(C,name)
f=figure('Name',name,'NumberTitle','off','Color','w','Units','centimeters', ...
    'Position',[1,1,C.figureSizeCm],'Visible',C.visible,'Renderer','painters');
end
function heading(f,y,s,C,fs,bold)
weight='normal'; if bold, weight='bold'; end
annotation(f,'textbox',[.03,y-.022,.94,.045],'String',s,'EdgeColor','none', ...
    'FontName',C.fontName,'FontSize',fs,'FontWeight',weight,'Interpreter','none');
end
function map=display_map(C)
map=jet(256); z=linspace(0,1,256).'; a=min(1,z/C.lowValueFade); a=a.^2.*(3-2*a);
map=a.*map+(1-a)*C.roadColor;
end
function V=corners(z)
L=z(6); W=z(7); c=cos(z(5)); s=sin(z(5));
V=[-L/2,-W/2;L/2,-W/2;L/2,W/2;-L/2,W/2]*[c,s;-s,c]+z(1:2);
end
function body(a,z,origin,color,role,C)
V=corners(z)-origin;
patch(a,V(:,1),V(:,2),color,'FaceAlpha',.92,'EdgeColor',[.02,.02,.03],'LineWidth',.9);
center=z(1:2)-origin; shift=-.20;
if strcmp(role,'o'), shift=.20; end
text(a,center(1)+shift*z(6)*cos(z(5)),center(2)+shift*z(6)*sin(z(5)),role, ...
    'HorizontalAlignment','center','FontWeight','bold','FontSize',C.fontSize-2, ...
    'FontName',C.fontName,'Clipping','on','Color','k');
if C.showSpeed
    offset=.5*(z(6)*abs(sin(z(5)))+z(7)*abs(cos(z(5))))+.12;
    align='bottom'; if strcmp(role,'o'), offset=-offset; align='top'; end
    text(a,center(1),center(2)+offset,sprintf('%.1f',hypot(z(3),z(4))), ...
        'HorizontalAlignment','center','VerticalAlignment',align,'FontName',C.fontName, ...
        'FontSize',C.fontSize-3,'BackgroundColor','w','Margin',.2,'Clipping','off');
end
end
function R=load_road(meta,C)
R=[];
if meta.dataset=="ngsim"
    S=jsondecode(fileread(fullfile(C.root,'vendor','matched_v13_ngsim_roads.json')));
    k=find(string({S.roads.site})==meta.site & string({S.roads.recording})==meta.recording);
    if isscalar(k), R=S.roads(k); R.yDir='normal'; R.laneStyle='-'; end
elseif meta.dataset=="highd" && strlength(string(C.highdMetaRoot))>0
    rec=char(meta.recording); file=fullfile(C.highdMetaRoot,[rec,'_recordingMeta.csv']);
    if ~isfile(file), file=fullfile(C.highdMetaRoot,'data',[rec,'_recordingMeta.csv']); end
    if ~isfile(file), return; end
    T=readtable(file,'TextType','string'); upper=str2double(split(T.upperLaneMarkings(1),';'));
    lower=str2double(split(T.lowerLaneMarkings(1),';')); edge=[upper([1,end]);lower([1,end])];
    inner=[upper(2:end-1);lower(2:end-1)]; R.edgeLines=straight(edge(:)); R.laneLines=straight(inner(:));
    R.yDir='reverse'; R.laneStyle='--';
end
end
function L=straight(y)
L=repmat(struct('x',[-10000,10000],'y',[]),numel(y),1);
for k=1:numel(y), L(k).y=[y(k),y(k)]; end
end
function draw_lines(a,L,origin,style,width)
for k=1:numel(L)
    plot(a,L(k).x(:)-origin(1),L(k).y(:)-origin(2),style,'Color','w','LineWidth',width);
end
end
function s=scene_name(scene)
switch char(scene)
    case 'CarFollowing', s='Car-following'; case 'LaneChange', s='Ego lane change'; case 'FrontCutIn', s='Cut-in';
    otherwise, s=char(scene);
end
end
function s=role_name(role)
switch char(role)
    case 'target_front', s='目标车道前车'; case 'original_front', s='原车道前车';
    case 'original_rear', s='原车道后车'; case 'incoming_vehicle', s='受切入车视角';
    case 'preceding_vehicle', s='前车'; otherwise, s=char(role);
end
end
function s=plane_name(C)
if strcmpi(C.plane,'peak'), s='共同预测峰值平面tau*(t)';
elseif strcmpi(C.plane,'current'), s='当前平面tau=0'; else, s=sprintf('固定预测平面tau=%.1f s',C.fixedTau); end
end

%% ========================= 输出与核对 ============================
function export_result(f,D,C,name)
if ~exist(C.outputDir,'dir'), mkdir(C.outputDir); end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
base=fullfile(C.outputDir,[char(name),'_',stamp]);
old=get(f,'Units'); set(f,'Units','centimeters'); pos=get(f,'Position'); set(f,'Units',old);
set(f,'PaperUnits','centimeters','PaperPosition',[0,0,pos(3:4)],'PaperSize',pos(3:4),'InvertHardcopy','off');
print(f,[base,'.png'],'-dpng',sprintf('-r%d',C.exportDPI)); print(f,[base,'.pdf'],'-dpdf','-painters');
try, print(f,[base,'.svg'],'-dsvg','-painters'); catch err, warning('V13Event:SVG','SVG导出失败：%s',err.message); end
savefig(f,[base,'.fig']); save([base,'.mat'],'D','-v7');
if ~iscell(D)
    T=table(D.tick,D.time,D.score,D.archivedScore,D.currentF,D.tauStar, ...
        D.peakSources(:,1),D.peakSources(:,2),D.peakSources(:,3),D.clearance,D.closing, ...
        'VariableNames',{'tick','time_s','S_recomputed','S_archived','F_current','tauStar_s','O_star','C_star','B_star','current_clearance_m','current_radial_closing_mps'});
    writetable(T,[base,'_series.csv']);
    values=nan(4,7);
    for k=1:4
        j=D.phaseIndex(k);
        if isfinite(j)
            values(k,:)=[D.time(j),D.tauStar(j),D.score(j),D.peakSources(j,:),D.clearance(j)];
        end
    end
    P=table(string(D.phaseNames(:)),D.anchorTicks(:),D.phaseIndex(:), ...
        values(:,1),values(:,2),values(:,3),values(:,4),values(:,5),values(:,6),values(:,7), ...
        'VariableNames',{'phase','anchor_tick','row_index','time_s','tauStar_s','S','O_star','C_star','B_star','current_clearance_m'});
    writetable(P,[base,'_stages.csv']);
end
fprintf('已导出真实案例：%s\n',base);
end
function report=check_data(D)
C=D.options; use=D.valid;
assert(all(D.score(use)>=0&D.score(use)<=1));
F=-expm1(-(D.peakSources(use,:)*C.parameters.weights(:)));
assert(max(abs(F-D.score(use)))<1e-10,'不能分别取三源峰值后合成。');
assert(all(isnan(D.score(~use))),'无效同步帧不应被补分。');
if isfield(D,'snapshots')
    for k=1:4
        s=D.snapshots{k}; if isempty(s), continue; end
        G=s.R.plane.fields;
        F=-expm1(-(C.parameters.weights(1)*G.occupancy+C.parameters.weights(2)*G.closing+C.parameters.weights(3)*G.bodyClearance));
        assert(max(abs(F(:)-G.combined(:)))<1e-10);
    end
end
report=struct('validFrames',nnz(use),'missingFrames',nnz(~use), ...
    'maxArchiveScoreError',D.maxArchiveScoreError,'scorePeakTime',D.time(D.peakIndex));
end
