function varargout = demo_v13_three_primitives(mode, varargin)
% DEMO_V13_THREE_PRIMITIVES  V13 双车三风险基元的平面空间演示。
% MATLAB R2022b；仅使用基础 MATLAB，不依赖额外工具箱或原 V13 工程。
%
% 最简单的运行方式：把本文件放到当前文件夹，在命令窗口输入
%   demo_v13_three_primitives
%
% 界面功能：跟车/本车换道/邻道对照；播放、单步、实际时间滑块；
%           当前平面/指定预测平面/峰值平面；保存当前图和计算结果。
%
% 重要物理口径：
% 1) 车辆状态 = [x, y, vx, vy, psi, L, W]，位置为车身中心，psi 单位 rad。
% 2) 实际观测时间 t 与当前帧内的预测时距 tau 是两个不同变量。
% 3) 四幅场图使用同一 tau；先合成三源，再沿本车预测中心路径取峰值。
% 4) 占用核是空间线索，不是精确车身；B 使用旋转矩形的欧氏轮廓净距。
% 5) 仅演示一个有序车对的 O/C/B 部分场；不含道路外缘或多车聚合。
% 6) 评分表示给定运动延续假设下的相对紧迫度，不是事故概率。
% 7) 内置场景是构造演示。每一帧的风险计算只使用该帧双车状态。
%
% 可选用法：
%   P = demo_v13_three_primitives('parameters');  % 取得参数及其中文注释
%   demo_v13_three_primitives('selftest');        % 几何、函数和参考值自检
%   T = demo_v13_three_primitives('scenario',2); % 取得第2个场景的状态序列
%   R = demo_v13_three_primitives('evaluate',E,O,P,X,Y,1.5);
%       在 tau=1.5 s 的公共平面计算二维场，同时计算整条预测路径评分。
%       X、Y 为 meshgrid 网格；传入 []、[] 时只计算几何和路径评分。
%       最后一个参数也可为 'peak'，自动显示综合峰值所在的预测平面。
%
% 例如独立计算一个换道车对：
%   P = demo_v13_three_primitives('parameters');
%   E = [0,0,20,0.8,atan2(0.8,20),4.8,1.9];
%   O = [13,3.2,12.5,-0.3,atan2(-0.3,12.5),4.8,1.9];
%   [X,Y] = meshgrid(-8:0.2:30,-5:0.2:9);
%   R = demo_v13_three_primitives('evaluate',E,O,P,X,Y,'peak');
%   imagesc(X(1,:),Y(:,1),R.plane.fields.occupancy);
%   axis xy equal tight; colorbar; caxis([0 1]);
%
% R.plane.fields：occupancy、closing、bodyClearance、combined（二维场）
% R.forecast.sources：各 tau 本车预测中心处的 [O,C,B]，N_tau x 3
% R.forecast.F：同一 tau 合成后的本车路径场值
% R.score / R.tauStar：综合路径峰值及其最早预测时距
% R.currentSources：tau=0 的本车中心基元；不能直接作为 R.score 的分解
% R.peakSources：共同 tauStar 处的三源，才对应综合峰值的来源解释

if nargin == 0 || isempty(mode), mode = 'gui'; end
switch lower(char(mode))
    case {'gui','demo'}
        h = create_demo();
        if nargout > 0, varargout{1} = h; end
    case 'parameters'
        varargout{1} = default_parameters();
    case 'evaluate'
        varargout{1} = evaluate_pair(varargin{:});
    case 'scenario'
        scene = 1;
        if ~isempty(varargin), scene = varargin{1}; end
        varargout{1} = example_scenario(scene);
    case 'selftest'
        answer = run_selftest();
        if nargout > 0, varargout{1} = answer; end
    otherwise
        error('V13Demo:Mode','未知模式：%s。直接运行不带参数的函数即可。',char(mode));
end
end

%% ======================== 模型参数 ================================
function P = default_parameters()
% 以下为论文归档的 V13 标定配置，不是通用危险阈值或驾驶人反应时长。
P.horizon = 3.4;                  % H：评分预测时域，s
P.forecastStep = 0.1;             % 预测网格步长，s
P.weights = [2.0, 4.5, 2.5];      % [占用O, 接近C, 预测净距B] 的非负权重
P.occupancyPeak = 0.92;           % 占用椭圆核峰值，无量纲
P.occupancyLongBuffer = 1.25;     % 占用核纵向缓冲，m
P.occupancyLatBuffer = 0.35;      % 占用核横向缓冲，m
P.closingCenter = 0.50;          % c0：速度响应中心，m/s
P.closingScale = 0.85;           % sv：速度响应尺度，m/s
P.minClosing = 0.20;             % 小于等于该接近速度时 C=0，m/s
P.lateralBuffer = 0.90;          % by：横向门控缓冲，m
P.lateralScale = 0.38;           % sy：横向门控平滑尺度，m
P.closingRange = 30.0;           % Lc：接近场作用距离尺度，m
P.kernelLatBuffer = 0.50;        % bK：车对空间核的横向缓冲，m
P.kernelEndTaper = 0.70;         % lK：车对核的软端窗尺度，m
P.clearanceReference = 3.00;     % ds：净距映射参考值，m
P.clearanceFar = 14.00;          % df：净距项的远距截断，m
P.clearanceScale = 1.40;         % sd：净距响应尺度，m
% 不在本演示中使用判别阈值：构造场景只说明函数响应与过程演化。
end

function P = complete_parameters(user)
% 允许只传入部分参数；拼写错误直接报错，避免参数被静默忽略。
P = default_parameters();
if nargin == 0 || isempty(user), return; end
if ~isstruct(user) || ~isscalar(user)
    error('V13Demo:Parameters','P 必须是标量结构体。');
end
names = fieldnames(user);
for k = 1:numel(names)
    if ~isfield(P,names{k})
        error('V13Demo:Parameters','未知参数字段：%s。',names{k});
    end
    P.(names{k}) = user.(names{k});
end
names = fieldnames(P);
for k = 1:numel(names)
    if strcmp(names{k},'weights'), continue; end
    validateattributes(P.(names{k}),{'numeric'},{'scalar','real','finite','nonnegative'},mfilename,names{k});
end
validateattributes(P.weights,{'numeric'},{'vector','numel',3,'real','finite','nonnegative'});
P.weights = double(P.weights(:).');
positive = {'forecastStep','closingScale','lateralScale','closingRange', ...
    'kernelLatBuffer','kernelEndTaper','clearanceScale'};
for k = 1:numel(positive)
    if P.(positive{k}) <= 0
        error('V13Demo:Parameters','参数 %s 必须为正。',positive{k});
    end
end
if P.occupancyPeak > 1 || P.clearanceFar <= P.clearanceReference
    error('V13Demo:Parameters','occupancyPeak 须不超过1，clearanceFar 须大于 clearanceReference。');
end
end

%% ================== 单帧评分：先同 tau 合成，再取峰值 ==============
function R = evaluate_pair(E,O,P,X,Y,tauView)
if nargin < 3, P = []; end
if nargin < 4, X = []; end
if nargin < 5, Y = []; end
if nargin < 6, tauView = 0; end
P = complete_parameters(P);
E = validate_state(E,'E'); O = validate_state(O,'O');
if xor(isempty(X),isempty(Y))
    error('V13Demo:Grid','X、Y 必须同时为空或同时提供。');
end
if ~isempty(X)
    validateattributes(X,{'numeric'},{'2d','real','finite'});
    validateattributes(Y,{'numeric'},{'2d','real','finite','size',size(X)});
end
tau = (0:P.forecastStep:P.horizon).';
% 修改 H 后仍保留时域端点，且不向 H 之外外推。
if P.horizon-tau(end) > 1e-10, tau(end+1,1) = P.horizon; end
n = numel(tau);
A = zeros(n,3); distances = zeros(n,1); closing = zeros(n,1);
ep = zeros(n,7); op = zeros(n,7);
for k = 1:n
    ep(k,:) = extrapolate_state(E,tau(k));
    op(k,:) = extrapolate_state(O,tau(k));
    [fields,g] = primitive_plane(ep(k,:),op(k,:),ep(k,1),ep(k,2),P);
    A(k,:) = [fields.occupancy,fields.closing,fields.bodyClearance];
    distances(k) = g.clearance; closing(k) = g.closingSpeed;
end
lambda = A*P.weights(:);
F = -expm1(-lambda);             % 数值稳定的 1-exp(-lambda)
[score,index] = max(F);           % MATLAB max 在并列时返回最早索引
if ischar(tauView) || isstring(tauView)
    if ~strcmpi(char(tauView),'peak')
        error('V13Demo:Tau','文字预测时距只能使用 ''peak''。');
    end
    tauView = tau(index);
end
validateattributes(tauView,{'numeric'},{'real','finite','scalar','nonnegative'});
if tauView > P.horizon+1e-10
    error('V13Demo:Tau','显示时距不能超过预测时域 H。');
end
Es = extrapolate_state(E,tauView); Os = extrapolate_state(O,tauView);
[plane,g] = primitive_plane(Es,Os,X,Y,P);
[atEgo,~] = primitive_plane(Es,Os,Es(1),Es(2),P);
R.parameters = P;
R.ego = E; R.other = O;
R.forecast = struct('tau',tau,'sources',A,'lambda',lambda,'F',F, ...
    'clearance',distances,'closingSpeed',closing,'ego',ep,'other',op);
R.score = score; R.peakIndex = index; R.tauStar = tau(index);
R.currentSources = A(1,:);
R.peakSources = A(index,:);
R.peakIntensities = A(index,:).*P.weights;
R.plane = struct('tau',tauView,'ego',Es,'other',Os, ...
    'geometry',g,'fields',plane,'atEgo',atEgo);
end

function Z = validate_state(Z,name)
validateattributes(Z,{'numeric'},{'vector','numel',7,'real','finite'},mfilename,name);
Z = double(Z(:).');
if any(Z(6:7) <= 0)
    error('V13Demo:State','车辆 %s 的车长和车宽必须为正。',name);
end
end

function Z = extrapolate_state(Z,tau)
% 预测仅延续当前速度及航向；不能在这里读取场景下一帧的真实状态。
Z(1:2) = Z(1:2)+tau*Z(3:4);
end

%% ============= 公共平面上的三个原始风险基元 ======================
function [fields,g] = primitive_plane(E,O,X,Y,P)
% E、O 已经是同一预测时刻的车身状态。
% X、Y 是二维查询点；几何和运动幅值属于“车对”，空间核决定其分布。
r = O(1:2)-E(1:2); u = O(3:4)-E(3:4);
rho = hypot(r(1),r(2));
hL = 0.5*(E(6)+O(6)); hW = 0.5*(E(7)+O(7));
[d,nearE,nearO,overlap] = rectangle_clearance(E,O);

% O：由目标车航向旋转的椭圆核。两车尺寸共同决定平滑核尺度。
dx = X-O(1); dy = Y-O(2);
along = dx*cos(O(5))+dy*sin(O(5));
across = -dx*sin(O(5))+dy*cos(O(5));
occupancy = P.occupancyPeak*exp(-0.5*((along/(hL+P.occupancyLongBuffer)).^2 ...
    +(across/(hW+P.occupancyLatBuffer)).^2));

% C：径向接近速度不是单独的纵向速度差。
% dot(r,u)<0 表示中心距离正在缩小；分离时只将“接近”截断为0。
c = max(0,-dot(r,u)/max(rho,1e-8));
if c <= P.minClosing
    Gv = 0;
else
    baseline = logistic(-P.closingCenter/P.closingScale);
    Gv = max(0,(logistic((c-P.closingCenter)/P.closingScale)-baseline)/(1-baseline));
end
normalE = [-sin(E(5)),cos(E(5))];
gPerp = abs(dot(r,normalE))-hW;   % 宽度投影近似，不是精确欧氏净距
Gy = logistic((P.lateralBuffer-gPerp)/P.lateralScale);
Gd = exp(-max(rho-hL,0)/P.closingRange); % 作用距离代理量，不是 d

% K：沿车对连线旋转的空间核；软端窗限制两车之外的长尾。
if rho > 1e-8, axisPair = r/rho; else, axisPair = [1,0]; end
mid = 0.5*(E(1:2)+O(1:2));
xi = (X-mid(1))*axisPair(1)+(Y-mid(2))*axisPair(2);
eta = -(X-mid(1))*axisPair(2)+(Y-mid(2))*axisPair(1);
sParallel = max(rho/2,hL/2); sPerp = hW/2+P.kernelLatBuffer;
window = logistic((xi+rho/2)/P.kernelEndTaper).* ...
    logistic((rho/2-xi)/P.kernelEndTaper);
atMid = logistic(rho/(2*P.kernelEndTaper));
K = min(1,exp(-0.5*((xi/sParallel).^2+(eta/sPerp).^2)) ...
    .*window/max(atMid^2,eps));
closing = Gv*Gy*Gd*K;

% B：旋转车身的最小欧氏净距 -> 有界幅值 h(d) -> 同一空间核 K。
% h(0)=1；d>=df 时 h=0；ds 只是响应参考值，不是通用安全边界。
low = logistic((P.clearanceReference-P.clearanceFar)/P.clearanceScale);
high = logistic(P.clearanceReference/P.clearanceScale);
if d >= P.clearanceFar
    h = 0;
else
    h = max(0,min(1,(logistic((P.clearanceReference-d)/P.clearanceScale)-low)/(high-low)));
end
bodyClearance = h*K;

% 三源之间采用非负加权相加，不加入 O*C、C*B 等乘积项。
lambda = P.weights(1)*occupancy+P.weights(2)*closing+P.weights(3)*bodyClearance;
fields = struct('occupancy',occupancy,'closing',closing, ...
    'bodyClearance',bodyClearance,'combined',-expm1(-lambda),'kernel',K);
g = struct('clearance',d,'overlap',overlap,'nearestE',nearE,'nearestO',nearO, ...
    'centerDistance',rho,'closingSpeed',c,'lateralMargin',gPerp, ...
    'velocityGate',Gv,'lateralGate',Gy,'distanceGate',Gd, ...
    'closingAmplitude',Gv*Gy*Gd,'clearanceAmplitude',h);
end

function y = logistic(x)
% 避免 exp 溢出；与 V13 原实现的 [-35,35] 截断一致。
y = 1./(1+exp(-max(-35,min(35,x))));
end

%% ================== 完整旋转矩形的最小欧氏净距 ==================
function V = vehicle_vertices(Z)
% 四个角按车身航向旋转，再平移到车心。绝不把车画成点质量。
local = [-Z(6)/2,-Z(7)/2; Z(6)/2,-Z(7)/2; ...
    Z(6)/2,Z(7)/2; -Z(6)/2,Z(7)/2];
c = cos(Z(5)); s = sin(Z(5));
V = local*[c,s;-s,c]+Z(1:2);
end

function [d,nearE,nearO,overlap] = rectangle_clearance(E,O)
A = vehicle_vertices(E); B = vehicle_vertices(O);
overlap = true;
% 分离轴定理：两矩形四种边法向任一投影分离，就没有相交。
for body = 1:2
    if body == 1, V = A; else, V = B; end
    for side = 1:2
        edge = V(side+1,:)-V(side,:); normal = [-edge(2),edge(1)];
        pa = A*normal.'; pb = B*normal.';
        if max(pa) < min(pb) || max(pb) < min(pa)
            overlap = false;
        end
    end
end
if overlap
    d = 0;
    % 相交时不画“非零最近连线”，避免和 d=0 矛盾。
    nearE = [NaN,NaN]; nearO = [NaN,NaN]; return;
end
d = inf; nearE = [NaN,NaN]; nearO = [NaN,NaN];
% 对分离的凸多边形，最小距离由一方顶点到另一方边线段取得。
for i = 1:4
    for j = 1:4
        next = mod(j,4)+1;
        q = closest_on_segment(A(i,:),B(j,:),B(next,:));
        z = norm(A(i,:)-q);
        if z < d, d = z; nearE = A(i,:); nearO = q; end
        q = closest_on_segment(B(i,:),A(j,:),A(next,:));
        z = norm(B(i,:)-q);
        if z < d, d = z; nearE = q; nearO = B(i,:); end
    end
end
end

function q = closest_on_segment(p,a,b)
ab = b-a;
fraction = max(0,min(1,dot(p-a,ab)/max(dot(ab,ab),1e-12)));
q = a+fraction*ab;
end

%% ===================== 三个物理连续的构造场景 ====================
function T = example_scenario(id)
validateattributes(id,{'numeric'},{'scalar','integer','>=',1,'<=',3});
t = (0:0.1:8).'; n = numel(t);
switch id
    case 1
        % 前车先减速，后车随后减速。位置为相应速度的解析积分。
        ve = 18-7*smooth_step(t,2.3,3.8);
        vo = 18-7*smooth_step(t,1.0,2.2);
        xe = 18*t-7*smooth_integral(t,2.3,3.8);
        xo = 20.8+18*t-7*smooth_integral(t,1.0,2.2);
        ye = zeros(n,1); yo = zeros(n,1); vye = ye; vyo = yo;
        name = '跟车：前车先减速，本车随后减速';
    case 2
        % 本车从下方车道进入上方目标车道，交互对象为目标车道前车。
        ve = 22-4*smooth_step(t,2.8,4.5); vo = 18+zeros(n,1);
        xe = 22*t-4*smooth_integral(t,2.8,4.5);
        xo = 24.8+18*t;
        ye = 3.6*smooth_step(t,1.0,4.5);
        vye = 3.6*smooth_derivative(t,1.0,4.5);
        yo = 3.6+zeros(n,1); vyo = zeros(n,1);
        name = '本车换道：横向侵入叠加纵向追近';
    case 3
        % 保持场景2完全相同的纵向运动，只取消本车横移。
        % 这是构造对照，不是通过标签筛选得到的“所有时刻都低风险”样本。
        ve = 22-4*smooth_step(t,2.8,4.5); vo = 18+zeros(n,1);
        xe = 22*t-4*smooth_integral(t,2.8,4.5); xo = 24.8+18*t;
        ye = zeros(n,1); yo = 3.6+zeros(n,1); vye = ye; vyo = zeros(n,1);
        name = '邻道对照：纵向运动与换道例相同，但不横移';
end
T = struct('time',t,'ego',[xe,ye,ve,vye,atan2(vye,ve),4.8*ones(n,1),1.9*ones(n,1)], ...
    'other',[xo,yo,vo,vyo,atan2(vyo,vo),4.8*ones(n,1),1.9*ones(n,1)],'name',name,'id',id);
end

function q = smooth_step(t,a,b)
z = max(0,min(1,(t-a)/(b-a)));
q = 10*z.^3-15*z.^4+6*z.^5;     % 端点一、二阶导数为0
end

function q = smooth_derivative(t,a,b)
z = max(0,min(1,(t-a)/(b-a)));
q = (30*z.^2-60*z.^3+30*z.^4)/(b-a);
end

function q = smooth_integral(t,a,b)
% 对 smooth_step 从 t=0 到当前时刻作解析积分，保证位置与速度一致。
z = max(0,min(1,(t-a)/(b-a)));
q = (b-a)*(2.5*z.^4-3*z.^5+z.^6)+max(t-b,0);
end

%% ============================ 演示界面 ============================
function fig = create_demo()
P = default_parameters();
% ------- 用户最常修改的演示参数在这里；不改变上面的模型定义 ---------
options.gridStep = 0.22;          % 二维网格间距，m；更小更细，但刷新更慢
options.initialTime = 2.0;        % 打开窗口时的实际时间，s
options.initialTau = 1.5;         % 打开窗口时显示的公共预测平面，s
options.plotFontSize = 10;        % 坐标轴字体，窗口较小时可改为9
options.exportDPI = 250;          % 保存当前六图的 PNG 分辨率

C = [0.12,0.38,0.58; 0.83,0.31,0.16; 0.48,0.28,0.65; 0.05,0.13,0.16];
vehicleColors = [0,.86,.94; .99,.82,.05]; % Risk Lab：青色本车、黄色前车
screen = get(groot,'ScreenSize');
w = min(1540,round(0.94*screen(3))); h = min(940,round(0.86*screen(4)));
fig = figure('Name','V13 | 双车三风险基元演示','NumberTitle','off', ...
    'Color','w','Units','pixels','Position',[max(10,(screen(3)-w)/2),max(30,(screen(4)-h)/2),w,h], ...
    'MenuBar','figure','ToolBar','figure','CloseRequestFcn',@onClose, ...
    'WindowKeyPressFcn',@onKey);
header = uicontrol(fig,'Style','text','Units','normalized','Position',[.012,.953,.976,.036], ...
    'BackgroundColor','w','HorizontalAlignment','left','FontSize',12,'FontWeight','bold', ...
    'String','正在预计算构造场景，请稍候……');
plotPanel = uipanel(fig,'Units','normalized','Position',[.006,.205,.988,.735], ...
    'BorderType','none','BackgroundColor','w');
layout = tiledlayout(plotPanel,2,3,'Padding','compact','TileSpacing','compact');
ax = gobjects(1,6);
for j = 1:6
    ax(j) = nexttile(layout,j);
    set(ax(j),'FontSize',options.plotFontSize,'Box','on','Layer','top');
end
colormap(fig,risk_lab_display_colormap(256));
for j = 1:4
    cb = colorbar(ax(j)); cb.Label.String = '无量纲值（统一色标）';
    cb.FontSize = max(8,options.plotFontSize-1);
end
controls = uipanel(fig,'Units','normalized','Position',[.008,.015,.984,.175], ...
    'BackgroundColor',[.96,.97,.98],'BorderType','line');
sceneMenu = uicontrol(controls,'Style','popupmenu','Units','normalized', ...
    'Position',[.005,.67,.205,.27],'String',{'跟车：前车减速','本车换道：目标车道前车','邻道对照：无横向侵入'}, ...
    'Value',1,'Callback',@onScene,'FontSize',10);
playButton = uicontrol(controls,'Style','pushbutton','Units','normalized', ...
    'Position',[.219,.67,.063,.27],'String','播放','Callback',@onPlay,'FontSize',10);
uicontrol(controls,'Style','pushbutton','Units','normalized','Position',[.29,.67,.049,.27], ...
    'String','<','Callback',@(~,~)stepFrame(-1),'TooltipString','上一帧 / 左方向键');
uicontrol(controls,'Style','pushbutton','Units','normalized','Position',[.346,.67,.049,.27], ...
    'String','>','Callback',@(~,~)stepFrame(1),'TooltipString','下一帧 / 右方向键');
uicontrol(controls,'Style','pushbutton','Units','normalized','Position',[.402,.67,.061,.27], ...
    'String','复位','Callback',@onReset,'TooltipString','回到 t=0');
uicontrol(controls,'Style','pushbutton','Units','normalized','Position',[.47,.67,.088,.27], ...
    'String','保存当前图','Callback',@onExport,'TooltipString','保存PNG与MAT，不覆盖已有文件');
viewMenu = uicontrol(controls,'Style','popupmenu','Units','normalized', ...
    'Position',[.572,.67,.265,.27],'String',{'当前平面：tau=0','指定预测平面：tau滑块','综合峰值平面：tau*'}, ...
    'Value',2,'Callback',@onView,'FontSize',10);
rateMenu = uicontrol(controls,'Style','popupmenu','Units','normalized', ...
    'Position',[.85,.67,.142,.27],'String',{'0.5x 播放','1x 播放','2x 播放'}, ...
    'Value',2,'Callback',@onRate,'FontSize',10);
uicontrol(controls,'Style','text','Units','normalized','Position',[.005,.36,.09,.22], ...
    'String','实际时间 t','HorizontalAlignment','left','BackgroundColor',controls.BackgroundColor);
timeSlider = uicontrol(controls,'Style','slider','Units','normalized','Position',[.095,.40,.41,.15], ...
    'Min',0,'Max',8,'Value',options.initialTime,'SliderStep',[.1/8,1/8],'Callback',@onTime);
timeText = uicontrol(controls,'Style','text','Units','normalized','Position',[.51,.36,.085,.22], ...
    'String','','BackgroundColor',controls.BackgroundColor);
uicontrol(controls,'Style','text','Units','normalized','Position',[.61,.36,.09,.22], ...
    'String','预测时距 tau','HorizontalAlignment','left','BackgroundColor',controls.BackgroundColor);
tauSlider = uicontrol(controls,'Style','slider','Units','normalized','Position',[.705,.40,.20,.15], ...
    'Min',0,'Max',max(P.horizon,.001),'Value',min(options.initialTau,P.horizon), ...
    'SliderStep',[min(1,P.forecastStep/max(P.horizon,.001)),min(1,.5/max(P.horizon,.001))], ...
    'Callback',@onTau);
tauText = uicontrol(controls,'Style','text','Units','normalized','Position',[.91,.36,.08,.22], ...
    'String','','BackgroundColor',controls.BackgroundColor);
message = uicontrol(controls,'Style','text','Units','normalized','Position',[.005,.02,.99,.26], ...
    'String','','HorizontalAlignment','left','FontSize',9,'BackgroundColor',controls.BackgroundColor);

app = struct('playing',false,'loopRunning',false,'busy',true,'rate',1,'index',1,'scene',1, ...
    'tau',min(options.initialTau,P.horizon),'trace',[],'snapshot',[]);
interactiveControls = findall(controls,'Type','uicontrol');
set(interactiveControls,'Enable','off');
drawnow;
loadScene(1,options.initialTime);

    function loadScene(id,startTime)
        if ~isgraphics(fig), return; end
        app.busy = true;
        set(interactiveControls,'Enable','off');
        app.playing = false; set(playButton,'String','播放');
        set(header,'String','正在预计算构造场景，请稍候……'); drawnow;
        if ~isgraphics(fig), return; end
        T = example_scenario(id); n = numel(T.time);
        T.results = cell(n,1); T.score = zeros(n,1); T.peakSources = zeros(n,3);
        for k = 1:n
            z = evaluate_pair(T.ego(k,:),T.other(k,:),P,[],[],0);
            T.results{k} = z; T.score(k) = z.score; T.peakSources(k,:) = z.peakSources;
        end
        app.trace = T; app.scene = id;
        [~,app.index] = min(abs(T.time-startTime));
        set(timeSlider,'Min',T.time(1),'Max',T.time(end), ...
            'SliderStep',[1/(n-1),min(1,10/(n-1))]);
        app.busy = false;
        set(interactiveControls,'Enable','on');
        renderFrame();
    end

    function renderFrame()
        if ~isgraphics(fig), return; end
        k = app.index; T = app.trace; R = T.results{k};
        E = T.ego(k,:); O = T.other(k,:);
        switch get(viewMenu,'Value')
            case 1, viewTau = 0;
            case 2
                % 与离散预测曲线对齐，避免显示时距和曲线采样点错位。
                [~,itau] = min(abs(R.forecast.tau-app.tau)); viewTau = R.forecast.tau(itau);
            case 3, viewTau = R.tauStar;
        end
        Es = extrapolate_state(E,viewTau); Os = extrapolate_state(O,viewTau);
        % 只平移显示坐标，不旋转、不改变车辆几何或模型计算。
        % 聚焦所选预测平面的车对，避免高速车在大范围道路图上过小。
        origin = Es(1:2); rel = Os(1:2)-origin;
        xmin = min(-10,rel(1)-7); xmax = max(26,rel(1)+7);
        ymin = min(-4,rel(2)-3.5); ymax = max(7,rel(2)+3.5);
        xr = linspace(xmin,xmax,max(50,ceil((xmax-xmin)/options.gridStep)+1));
        yr = linspace(ymin,ymax,max(40,ceil((ymax-ymin)/options.gridStep)+1));
        [X,Y] = meshgrid(xr+origin(1),yr+origin(2));
        [fields,g] = primitive_plane(Es,Os,X,Y,P);
        [atEgo,~] = primitive_plane(Es,Os,Es(1),Es(2),P);
        R.plane = struct('tau',viewTau,'ego',Es,'other',Os,'geometry',g,'fields',fields,'atEgo',atEgo);
        names = {'occupancy','closing','bodyClearance','combined'};
        titles = {'A 占用场 O：目标车周围的空间支持', ...
            'B 接近场 C：径向接近与横向门控', ...
            'C 预测净距场 B：旋转车身净距映射', ...
            'D 同一预测平面的三源有界合成场 F'};
        for j = 1:4
            a = ax(j); cla(a); hold(a,'on');
            draw_display_road(a,[xmin,xmax],origin(2),true);
            imagesc(a,xr,yr,fields.(names{j})); set(a,'YDir','normal');
            % 标线在风险填色之后叠加；仅作显示，不进入风险计算。
            draw_display_road(a,[xmin,xmax],origin(2),false);
            % 淡色虚线：当前实际车身；实线：本次共同 tau 下的预测车身。
            draw_body(a,E,origin,[.55,.60,.65],false,'--','');
            draw_body(a,O,origin,[.55,.60,.65],false,'--','');
            draw_body(a,Es,origin,vehicleColors(1,:),true,'-','e');
            draw_body(a,Os,origin,vehicleColors(2,:),true,'-','o');
            plot(a,R.forecast.ego(:,1)-origin(1),R.forecast.ego(:,2)-origin(2), ...
                ':','Color',vehicleColors(1,:),'LineWidth',1.15,'HandleVisibility','off');
            plot(a,R.forecast.other(:,1)-origin(1),R.forecast.other(:,2)-origin(2), ...
                ':','Color',vehicleColors(2,:),'LineWidth',1.15,'HandleVisibility','off');
            plot(a,0,0,'ko','MarkerSize',4,'MarkerFaceColor','w','HandleVisibility','off');
            % 净距图与综合图画出精确最近点对；预测重叠时 d=0，不画假连线。
            if j >= 3 && ~g.overlap
                q = [g.nearestE;g.nearestO]-origin;
                plot(a,q(:,1),q(:,2),'-','Color',C(3,:),'LineWidth',2.2,'HandleVisibility','off');
                plot(a,q(:,1),q(:,2),'o','Color',C(3,:),'MarkerSize',3,'HandleVisibility','off');
            end
            if j == 1
                detail = sprintf('alpha=%.2f；尺寸与航向决定核的尺度和方向',P.occupancyPeak);
            elseif j == 2
                detail = sprintf('c=%.2f m/s；Gv=%.2f，Gy=%.2f，Gd=%.2f', ...
                    g.closingSpeed,g.velocityGate,g.lateralGate,g.distanceGate);
            elseif j == 3
                detail = sprintf('d=%.2f m；h(d)=%.3f',g.clearance,g.clearanceAmplitude);
                if g.overlap, detail = [detail,'；此预测平面车身接触/重叠']; end
            else
                detail = sprintf('F(本车预测中心)=%.3f；整条路径峰值 S(t)=%.3f',atEgo.combined,R.score);
            end
            title(a,{titles{j},detail},'Interpreter','none','FontSize',options.plotFontSize);
            axis(a,'equal'); xlim(a,[xmin,xmax]); ylim(a,[ymin,ymax]); caxis(a,[0,1]);
            xlabel(a,'相对纵向位置 x (m)'); ylabel(a,'相对横向位置 y (m)');
            set(a,'Box','on'); hold(a,'off');
        end
        % E图：同一个观测帧内部，tau 轴上的三基元与合成场。
        a = ax(5); cla(a); hold(a,'on');
        handles = gobjects(1,4);
        for j = 1:3
            handles(j) = plot(a,R.forecast.tau,R.forecast.sources(:,j),'Color',C(j,:),'LineWidth',1.5);
        end
        handles(4) = plot(a,R.forecast.tau,R.forecast.F,'Color',C(4,:),'LineWidth',2.2);
        xline(a,viewTau,'--','显示 tau','Color',[.45,.45,.45],'LabelVerticalAlignment','bottom', ...
            'HandleVisibility','off');
        plot(a,R.tauStar,R.score,'kp','MarkerSize',10,'MarkerFaceColor',[1,.85,.2],'HandleVisibility','off');
        title(a,{'E 当前观测帧内部：预测路径上的采样',sprintf('tau*=%.1f s；先同 tau 合成，再取最大值',R.tauStar)}, ...
            'Interpreter','none','FontSize',options.plotFontSize);
        xlim(a,[0,max(.1,P.horizon)]); ylim(a,[-.02,1.06]); grid(a,'on');
        xlabel(a,'预测时距 tau (s)'); ylabel(a,'原始基元值 / 有界场值');
        legend(a,handles,{'O','C','B','合成场 F'},'Location','best','FontSize',8); hold(a,'off');
        % F图：每个实际时刻都独立重新外推。来源取该帧共同 tauStar，
        % 而不是分别取 O/C/B 各自的峰值，也不是简单使用 tau=0 的分量。
        a = ax(6); cla(a); hold(a,'on');
        for j = 1:3
            handles(j) = plot(a,T.time,T.peakSources(:,j),'Color',C(j,:),'LineWidth',1.25);
        end
        handles(4) = plot(a,T.time,T.score,'Color',C(4,:),'LineWidth',2.2);
        xline(a,T.time(k),':','当前 t','HandleVisibility','off');
        plot(a,T.time(k),T.score(k),'ko','MarkerFaceColor','w','MarkerSize',5,'HandleVisibility','off');
        title(a,{'F 实际时间演化：每帧重新外推','三源取每帧同一 tau*；原始基元不能直接相加得到 S'}, ...
            'Interpreter','none','FontSize',options.plotFontSize);
        xlim(a,[T.time(1),T.time(end)]); ylim(a,[-.02,1.06]); grid(a,'on');
        xlabel(a,'实际观测时间 t (s)'); ylabel(a,'原始基元值 / 综合评分');
        legend(a,handles,{'O@tau*','C@tau*','B@tau*','S(t)'},'Location','best','FontSize',8); hold(a,'off');
        set(header,'String',sprintf('%s | t=%.1f s | 公共显示平面 tau=%.1f s | S(t)=%.3f，tau*=%.1f s', ...
            T.name,T.time(k),viewTau,R.score,R.tauStar));
        set(timeSlider,'Value',T.time(k)); set(timeText,'String',sprintf('%.1f / %.1f s',T.time(k),T.time(end)));
        set(tauText,'String',sprintf('%.1f s',viewTau));
        set(tauSlider,'Value',viewTau);
        set(message,'String',sprintf(['青色车 e / 黄色车 o；实线车身属于公共显示平面，灰虚线为当前车身（视窗内）。\n', ...
            '原点为该预测平面的本车中心；四图统一色标，不作逐图归一化。']));
        if get(viewMenu,'Value') == 2, set(tauSlider,'Enable','on'); else, set(tauSlider,'Enable','off'); end
        app.snapshot = struct('evaluation',R,'actualTime',T.time(k),'origin',origin, ...
            'xRelative',xr,'yRelative',yr,'XWorld',X,'YWorld',Y,'scenario',T.name);
        drawnow limitrate;
    end

    function onScene(~,~), loadScene(get(sceneMenu,'Value'),0); end
    function onView(~,~), renderFrame(); end
    function onTau(~,~), app.tau = get(tauSlider,'Value'); renderFrame(); end
    function onRate(~,~)
        rates = [.5,1,2]; app.rate = rates(get(rateMenu,'Value'));
    end
    function onTime(~,~)
        [~,app.index] = min(abs(app.trace.time-get(timeSlider,'Value'))); renderFrame();
    end
    function stepFrame(direction)
        app.playing = false; set(playButton,'String','播放');
        app.index = min(numel(app.trace.time),max(1,app.index+direction)); renderFrame();
    end
    function onReset(~,~), app.playing = false; app.index = 1; set(playButton,'String','播放'); renderFrame(); end
    function onPlay(~,~)
        if app.playing
            app.playing = false; set(playButton,'String','播放'); return;
        end
        if app.index == numel(app.trace.time), app.index = 1; end
        app.playing = true; set(playButton,'String','暂停');
        if app.loopRunning, return; end
        app.loopRunning = true;
        % 不创建 timer，避免关窗后残留定时器；drawnow/pause 允许控件响应。
        cleaner = onCleanup(@finishPlay); %#ok<NASGU>
        while isgraphics(fig) && app.playing
            frameClock = tic;
            renderFrame();
            pause(max(.001,.1/app.rate-toc(frameClock)));
            if ~isgraphics(fig) || ~app.playing, break; end
            if app.index >= numel(app.trace.time), break; end
            app.index = app.index+1;
        end
    end
    function finishPlay()
        app.playing = false; app.loopRunning = false;
        if isgraphics(playButton), set(playButton,'String','播放'); end
    end
    function onKey(~,event)
        if app.busy, return; end
        switch event.Key
            case 'rightarrow', stepFrame(1);
            case 'leftarrow', stepFrame(-1);
            case 'space', onPlay([],[]);
        end
    end
    function onExport(~,~)
        app.playing = false; set(playButton,'String','播放');
        folder = fullfile(fileparts(mfilename('fullpath')),'v13_demo_exports');
        if ~exist(folder,'dir'), mkdir(folder); end
        stamp = char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
        name = fullfile(folder,sprintf('scene%d_t%04d_tau%03d_%s',app.scene, ...
            round(app.snapshot.actualTime*10),round(app.snapshot.evaluation.plane.tau*10),stamp));
        snapshot = app.snapshot; parameters = P; %#ok<NASGU>
        try
            % 导出 tiledlayout 而不是整个窗口，防止底部按钮遮挡坐标轴。
            exportgraphics(layout,[name,'.png'],'Resolution',options.exportDPI);
            save([name,'.mat'],'snapshot','parameters');
            set(message,'String',['已保存 PNG 和 MAT：',name]);
        catch err
            warning('V13Demo:Export','导出失败：%s',err.message);
            set(message,'String',['导出失败：',err.message]);
        end
    end
    function onClose(~,~)
        app.playing = false; delete(fig);
    end
end

function draw_body(ax,Z,origin,color,filled,lineStyle,label)
V = vehicle_vertices(Z)-origin;
if filled
    face = color; alpha = .92; edge = [.02,.02,.03];
else
    face = 'none'; alpha = 1; edge = color;
end
patch(ax,'XData',V(:,1),'YData',V(:,2),'FaceColor',face,'FaceAlpha',alpha, ...
    'EdgeColor',edge,'LineStyle',lineStyle,'LineWidth',1.35,'Clipping','on','HandleVisibility','off');
if filled
    % 沿用 risk_lab_player：黑边实心矩形、黑色角色字和白底瞬时速度。
    text(ax,Z(1)-origin(1),Z(2)-origin(2),label,'HorizontalAlignment','center', ...
        'FontWeight','bold','FontSize',8,'Color',[.05,.05,.05], ...
        'Clipping','on','HandleVisibility','off');
    offset = .5*(Z(6)*abs(sin(Z(5)))+Z(7)*abs(cos(Z(5))))+.20;
    text(ax,Z(1)-origin(1),Z(2)-origin(2)+offset,sprintf('%.1f m/s',hypot(Z(3),Z(4))), ...
        'HorizontalAlignment','center','VerticalAlignment','bottom','FontSize',8, ...
        'Color',[.12,.12,.12],'BackgroundColor','w','Margin',1,'Interpreter','none', ...
        'Clipping','on','HandleVisibility','off');
end
end

function map = risk_lab_display_colormap(n)
% Risk Lab使用jet；仅将低值色段与浅灰路面混合，消除整幅深色铺底。
% 此处只生成固定色谱：不改CData，不按帧/面板归一化，CLim仍为[0,1]。
map = jet(n);
z = linspace(0,1,n).';
fade = min(1,z/.18);             % 0.18仅控制低值背景的显示过渡
fade = fade.^2.*(3-2*fade);
map = fade.*map+(1-fade)*[.90,.92,.93];
end

function draw_display_road(ax,xRange,originY,backgroundOnly)
% 保留原演示的三条横向位置：外侧实线、中央虚线，仅改变道路样式。
bounds = [-1.8,5.4]-originY;
if backgroundOnly
    set(ax,'Color',[.90,.92,.93]);
    patch(ax,[xRange(1),xRange(2),xRange(2),xRange(1)], ...
        [bounds(1),bounds(1),bounds(2),bounds(2)],[.90,.92,.93], ...
        'EdgeColor','none','HandleVisibility','off');
    return;
end
for y = bounds
    plot(ax,xRange,[y,y],'-','Color',[1,1,1],'LineWidth',1.6,'HandleVisibility','off');
end
plot(ax,xRange,[1.8,1.8]-originY,'--','Color',[1,1,1], ...
    'LineWidth',1.1,'HandleVisibility','off');
end

%% ========================= 无界面数学自检 =========================
function answer = run_selftest()
% 本自检不需要绘图，供 MATLAB R2022b 运行。既检查几何恒等性质，
% 也使用六个已归档 US-101 参考评分，避免只检查代码自己的重复公式。
P = default_parameters(); P0 = P; P0.horizon = 0;
passed = {};
E = [0,0,18,0,0,4.8,1.9]; O = [6,3,16,0,0,4.8,1.9];
R = evaluate_pair(E,O,P0,0,0,0);
assert(abs(R.plane.geometry.clearance-hypot(1.2,1.1)) < 1e-12, ...
    '轴对齐矩形净距不正确。');
passed{end+1} = '轴对齐矩形的精确轮廓距离';

O2 = [1,0,18,0,.35,4.8,1.9];
R = evaluate_pair(E,O2,P0,0,0,0);
assert(R.plane.geometry.overlap && R.plane.geometry.clearance == 0 ...
    && abs(R.plane.geometry.clearanceAmplitude-1) < 1e-12, ...
    '旋转车身重叠时应 d=0 且 h(d)=1。');
passed{end+1} = '旋转矩形重叠及接触幅值';

O = [14,0,18,0,0,4.8,1.9];
[X,Y] = meshgrid(-5:1:20,-3:1:5);
R = evaluate_pair(E,O,P0,X,Y,0);
assert(all(R.plane.fields.closing(:) == 0),'同速时接近基元应为0。');
O(3) = 20; R = evaluate_pair(E,O,P0,X,Y,0);
assert(all(R.plane.fields.closing(:) == 0),'正在远离时接近基元应为0。');
passed{end+1} = '无追近与远离状态的接近项';

O = [60,0,18,0,0,4.8,1.9];
R = evaluate_pair(E,O,P0,X,Y,0);
assert(all(R.plane.fields.bodyClearance(:) == 0),'远距截断不正确。');
passed{end+1} = '净距基元的远距截断';

O = [9,0,15,0,0,4.8,1.9]; R1 = evaluate_pair(E,O,P0,0,0,0);
O(2) = 3.6; R2 = evaluate_pair(E,O,P0,0,0,0);
assert(R2.plane.geometry.lateralGate < R1.plane.geometry.lateralGate ...
    && R2.plane.fields.closing < R1.plane.fields.closing, ...
    '邻道横向门控未降低当前接近场。');
passed{end+1} = '横向关联对接近场的约束';

E = [0,0,20,.8,atan2(.8,20),4.8,1.9];
O = [13,3.2,12.5,-.3,atan2(-.3,12.5),4.8,1.9];
tau = 1.5; q = E(1:2)+tau*E(3:4);
R = evaluate_pair(E,O,P,q(1),q(2),tau);
it = find(abs(R.forecast.tau-tau) < 1e-10,1);
assert(abs(R.plane.fields.combined-R.forecast.F(it)) < 1e-12 ...
    && abs(R.score-max(R.forecast.F)) < 1e-12, ...
    '空间场的路径采样或共同预测时距不一致。');
assert(abs(R.score-(-expm1(-sum(R.peakSources.*P.weights)))) < 1e-12, ...
    '共同峰值时距处的三源不能重构综合评分。');
passed{end+1} = '空间场/路径评分一致及共同峰值来源';

shift = [101,-37]; E2 = E; O2 = O;
E2(1:2) = E2(1:2)+shift; O2(1:2) = O2(1:2)+shift;
R2 = evaluate_pair(E2,O2,P,q(1)+shift(1),q(2)+shift(2),tau);
assert(abs(R.score-R2.score) < 1e-12 ...
    && abs(R.plane.fields.combined-R2.plane.fields.combined) < 1e-12, ...
    '整体平移改变了场值。');
angle = .71; Q = [cos(angle),-sin(angle);sin(angle),cos(angle)];
E2 = E; O2 = O;
E2(1:2) = (Q*E(1:2).').'; E2(3:4) = (Q*E(3:4).').'; E2(5) = E(5)+angle;
O2(1:2) = (Q*O(1:2).').'; O2(3:4) = (Q*O(3:4).').'; O2(5) = O(5)+angle;
qr = Q*q.'; R2 = evaluate_pair(E2,O2,P,qr(1),qr(2),tau);
assert(abs(R.score-R2.score) < 1e-12 ...
    && abs(R.plane.fields.combined-R2.plane.fields.combined) < 1e-12, ...
    '共同旋转改变了场值。');
passed{end+1} = '整体平移与旋转不变性';

% 六个参考值来自先前 ACT 增补包的 fig03_evolution_cases.csv。
% 输入在该CSV中已舍入，因此使用2e-5容差，而不是要求二进制完全相同。
refE = [ ...
 181.1281,-6.260521,12.09855,-.2397281,-.01981201,3.9624,1.79832; ...
 397.3387,-8.720907,2.791312,-.05671741,-.02031647,4.2672,1.95072; ...
 551.6308,-2.302439,9.145868,-.03685745,-.004029934,4.572,1.95072; ...
 419.7185,-16.29151,5.67373,-.01807481,-.003185691,4.7244,2.10312; ...
 95.76182,-11.75056,10.39272,-.08931089,-.008593389,4.8768,1.49352; ...
 42.72436,-14.26581,11.30066,1.838442,.1612717,4.4196,1.79832];
refO = [ ...
 197.2792,-5.846747,12.29855,.2966954,.02411975,4.4196,1.64592; ...
 408.6638,-8.788606,1.135684,-.01222555,-.01076451,4.2672,1.79832; ...
 566.2009,-3.185652,9.138284,-.3096166,-.03386831,4.7244,1.95072; ...
 433.1882,-17.10562,2.828501,.00614793,.002173562,4.1148,2.10312; ...
 111.3606,-8.914496,12.26299,-.334694,-.02728625,5.334,2.25552; ...
 56.52958,-11.71214,9.050529,-.5657773,-.06243194,7.7724,2.5908];
expected = [.0232325447525825;.929811683441650;.0867380580736641; ...
    .980180063468308;.0349165831199267;.805178384373106];
errors = zeros(size(expected));
for k = 1:numel(expected)
    R = evaluate_pair(refE(k,:),refO(k,:),P,[],[],0);
    errors(k) = abs(R.score-expected(k));
end
assert(max(errors) < 2e-5,'与归档V13参考评分不一致。');
passed{end+1} = '六个真实车对的归档评分核对';

for id = 1:3
    T = example_scenario(id);
    for k = 1:numel(T.time)
        [d,~,~,overlap] = rectangle_clearance(T.ego(k,:),T.other(k,:));
        assert(d > 0 && ~overlap,'内置场景出现了非预期的实际车身碰撞。');
    end
end
passed{end+1} = '三个构造场景实际车身始终分离';
answer = struct('passed',true,'checks',{passed},'maxReferenceError',max(errors));
fprintf('\nV13 三基元自检通过：%d 组检查。\n',numel(passed));
for k = 1:numel(passed), fprintf('  [%d] %s\n',k,passed{k}); end
fprintf('六个归档参考值的最大绝对误差：%.3g（容差2e-5）。\n\n',max(errors));
end
