function radar_layout_simulator()
% RADAR_LAYOUT_SIMULATOR
% 双 LD2450 安装布局、封装碰撞约束、探测覆盖与坐标转换交互仿真
%
% 使用方法：
% 1. 将本文件保存为 radar_layout_simulator.m
% 2. 在 MATLAB 命令窗口运行：radar_layout_simulator
%
% 坐标约定：
%   全局坐标系：X 向右，Y 向前；云台中心暂设为 (0,0)
%   雷达局部坐标系：x 向右，y 沿雷达正前方
%   yaw_deg：从全局 +Y 方向向右旋转为正，向左为负
%   雷达局部坐标转换到全局坐标：
%       [Xg;Yg] = [cos(yaw) sin(yaw); -sin(yaw) cos(yaw)]*[xr;yr] + [Xr;Yr]
%
% 几何模型假设：
%   1. 雷达封装为 40 mm（沿前后方向）x 15 mm（左右宽度）的矩形。
%   2. 雷达中心点为安装位置，封装长边沿雷达正前方方向。
%   3. 水平探测视场角为 120°（±60°），最大探测距离默认 6000 mm。
%   4. 覆盖范围采用二维扇形近似，不代表真实环境中的可靠探测边界。
%   5. 最小安装间隙通过扩大矩形长宽进行保守碰撞检测。
%   6. LD2450 输出坐标的正负方向应以实际协议/实测为准。
%
% 注意：
%   maxRange、FOV、雷达坐标方向、安装位置和 yaw 均可在下方参数区修改。
%   该模型为俯视二维几何仿真，不计算垂直方向覆盖、墙体遮挡和多径效应。

clc;

%% ======================== 可修改参数区 =========================
P.packageLength_mm = 400;       % 封装长度：沿雷达前后方向
P.packageWidth_mm  = 15;       % 封装宽度：左右方向
P.minGap_mm        = 10;        % 两个封装之间要求的最小间隙
P.fov_deg          = 120;      % 水平视场角
P.maxRange_mm      = 6000;     % 最大探测距离：请按实际使用条件修改
P.workspaceX_mm    = [-6500 6500];
P.workspaceY_mm    = [-6500 6500];
P.gridStep_mm      = 100;      % 盲区栅格分辨率，越小越精细但计算越慢

% 初始布局：左右分置，分别朝向左前方和右前方
P.radar1 = struct('x', -150, 'y', 0, 'yaw', -45);
P.radar2 = struct('x',  150, 'y', 0, 'yaw',  45);

% 用于演示坐标换算的雷达局部目标点（mm）
P.demoTargetLocal_mm = [500; 2500];

% 坐标轴是否显示毫米
P.axisUnit = 'mm';

%% ======================== 创建交互界面 =========================
fig = figure('Name','双 LD2450 布局与覆盖范围仿真',...
    'NumberTitle','off','Color',[0.96 0.97 0.98],...
    'Position',[80 60 1320 850], 'MenuBar','none');

ax = axes('Parent',fig,'Units','normalized',...
    'Position',[0.07 0.25 0.68 0.70]);
hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
xlabel(ax,'全局 X / mm'); ylabel(ax,'全局 Y / mm');
title(ax,'双雷达安装位置、封装限位、覆盖范围与盲区');

panel = uipanel('Parent',fig,'Units','normalized',...
    'Position',[0.77 0.06 0.21 0.89],...
    'Title','布局参数（拖动滑块）','FontSize',11);

% Slider specifications: {label, field, min, max, initial, y-position}
spec = {
    'Radar 1 X (mm)','r1x',-500,500,P.radar1.x,0.88
    'Radar 1 Y (mm)','r1y',-500,500,P.radar1.y,0.76
    'Radar 1 yaw (deg)','r1yaw',-180,180,P.radar1.yaw,0.64
    'Radar 2 X (mm)','r2x',-500,500,P.radar2.x,0.48
    'Radar 2 Y (mm)','r2y',-500,500,P.radar2.y,0.36
    'Radar 2 yaw (deg)','r2yaw',-180,180,P.radar2.yaw,0.24
    };

sliders = struct();
valueTexts = struct();

for k = 1:size(spec,1)
    label = spec{k,1};
    key = spec{k,2};
    vmin = spec{k,3};
    vmax = spec{k,4};
    v0 = spec{k,5};
    ypos = spec{k,6};

    uicontrol(panel,'Style','text','Units','normalized',...
        'Position',[0.06 ypos+0.045 0.88 0.035],...
        'String',label,'HorizontalAlignment','left',...
        'BackgroundColor',get(panel,'BackgroundColor'));

    sliders.(key) = uicontrol(panel,'Style','slider','Units','normalized',...
        'Position',[0.06 ypos 0.70 0.045],...
        'Min',vmin,'Max',vmax,'Value',v0,...
        'SliderStep',[1/(vmax-vmin), 10/(vmax-vmin)],...
        'Callback',@updatePlot);

    valueTexts.(key) = uicontrol(panel,'Style','text','Units','normalized',...
        'Position',[0.78 ypos 0.18 0.045],...
        'String',num2str(v0,'%.0f'),...
        'BackgroundColor',get(panel,'BackgroundColor'));
end

uicontrol(panel,'Style','pushbutton','Units','normalized',...
    'Position',[0.06 0.11 0.88 0.065],...
    'String','恢复初始布局','FontSize',10,...
    'Callback',@resetLayout);

infoText = uicontrol(panel,'Style','text','Units','normalized',...
    'Position',[0.05 0.015 0.90 0.075],...
    'String','初始化中...','HorizontalAlignment','left',...
    'BackgroundColor',get(panel,'BackgroundColor'),...
    'FontSize',8);

% 图例说明
annotation(fig,'textbox',[0.07 0.055 0.68 0.15],...
    'String',{...
    '图例：蓝/橙矩形=雷达封装；半透明扇形=探测覆盖；绿色=双雷达重叠区域；红色点=未覆盖盲区；',...
    '圆点/虚线=演示目标坐标换算。红色封装边框表示封装间距不足或发生碰撞。',...
    '滑块可动态改变雷达安装位置和朝向。'},...
    'FitBoxToText','off','EdgeColor',[0.75 0.75 0.75],...
    'BackgroundColor','white','FontSize',8);

% 保存界面句柄，便于回调访问
handles.P = P;
handles.ax = ax;
handles.fig = fig;
handles.sliders = sliders;
handles.valueTexts = valueTexts;
handles.infoText = infoText;
guidata(fig,handles);

updatePlot();

%% ======================== 回调函数 =============================
    function updatePlot(~,~)
        h = guidata(fig);
        p = h.P;

        p.radar1.x   = get(h.sliders.r1x,'Value');
        p.radar1.y   = get(h.sliders.r1y,'Value');
        p.radar1.yaw = get(h.sliders.r1yaw,'Value');
        p.radar2.x   = get(h.sliders.r2x,'Value');
        p.radar2.y   = get(h.sliders.r2y,'Value');
        p.radar2.yaw = get(h.sliders.r2yaw,'Value');

        keys = fieldnames(h.valueTexts);
        for ii = 1:numel(keys)
            key = keys{ii};
            set(h.valueTexts.(key),'String',sprintf('%.0f',get(h.sliders.(key),'Value')));
        end

        drawScene(h.ax,p,h.infoText);
        drawnow limitrate;
    end

    function resetLayout(~,~)
        h = guidata(fig);
        set(h.sliders.r1x,'Value',h.P.radar1.x);
        set(h.sliders.r1y,'Value',h.P.radar1.y);
        set(h.sliders.r1yaw,'Value',h.P.radar1.yaw);
        set(h.sliders.r2x,'Value',h.P.radar2.x);
        set(h.sliders.r2y,'Value',h.P.radar2.y);
        set(h.sliders.r2yaw,'Value',h.P.radar2.yaw);
        updatePlot();
    end
end

%% ======================== 场景绘制函数 =========================
function drawScene(ax,p,infoText)
cla(ax);
hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');

% 栅格点：用于计算双雷达覆盖与盲区
xv = p.workspaceX_mm(1):p.gridStep_mm:p.workspaceX_mm(2);
yv = p.workspaceY_mm(1):p.gridStep_mm:p.workspaceY_mm(2);
[X,Y] = meshgrid(xv,yv);

[cov1,~,~] = pointsInRadarCoverage(X,Y,p.radar1,p);
[cov2,~,~] = pointsInRadarCoverage(X,Y,p.radar2,p);

blind = ~(cov1 | cov2);
overlap = cov1 & cov2;

% 绘制盲区栅格点（抽样绘制，避免图像过密）
blindIdx = find(blind);
if ~isempty(blindIdx)
    maxPts = 18000;
    if numel(blindIdx) > maxPts
        blindIdx = blindIdx(round(linspace(1,numel(blindIdx),maxPts)));
    end
    scatter(ax,X(blindIdx),Y(blindIdx),5,[0.90 0.35 0.32],...
        'filled','MarkerFaceAlpha',0.22,'MarkerEdgeAlpha',0.15);
end

% 绘制覆盖扇形
drawCoverage(ax,p.radar1,p,[0.20 0.48 0.88],0.20);
drawCoverage(ax,p.radar2,p,[0.95 0.58 0.16],0.20);

% 重叠区域以绿色点显示
overlapIdx = find(overlap);
if ~isempty(overlapIdx)
    maxPts = 9000;
    if numel(overlapIdx) > maxPts
        overlapIdx = overlapIdx(round(linspace(1,numel(overlapIdx),maxPts)));
    end
    scatter(ax,X(overlapIdx),Y(overlapIdx),5,[0.15 0.68 0.38],...
        'filled','MarkerFaceAlpha',0.35,'MarkerEdgeAlpha',0.15);
end

% 绘制封装和安装中心
rect1 = radarRectangle(p.radar1,p.packageLength_mm,p.packageWidth_mm);
rect2 = radarRectangle(p.radar2,p.packageLength_mm,p.packageWidth_mm);
expanded1 = radarRectangle(p.radar1,p.packageLength_mm+p.minGap_mm,...
    p.packageWidth_mm+p.minGap_mm);
expanded2 = radarRectangle(p.radar2,p.packageLength_mm+p.minGap_mm,...
    p.packageWidth_mm+p.minGap_mm);

isCollision = polygonsIntersect(expanded1,expanded2);

if isCollision
    edge1 = [0.85 0.05 0.05];
    edge2 = [0.85 0.05 0.05];
    statusStr = '封装限位冲突：两雷达间距不足（含安全间隙）';
else
    edge1 = [0.05 0.20 0.65];
    edge2 = [0.75 0.32 0.02];
    statusStr = '封装限位检查：通过';
end

patch(ax,rect1(:,1),rect1(:,2),[0.20 0.48 0.88],...
    'FaceAlpha',0.95,'EdgeColor',edge1,'LineWidth',2);
patch(ax,rect2(:,1),rect2(:,2),[0.95 0.58 0.16],...
    'FaceAlpha',0.95,'EdgeColor',edge2,'LineWidth',2);

% 雷达中心和朝向箭头
plot(ax,p.radar1.x,p.radar1.y,'ko','MarkerFaceColor','w','MarkerSize',5);
plot(ax,p.radar2.x,p.radar2.y,'ko','MarkerFaceColor','w','MarkerSize',5);
drawHeading(ax,p.radar1,p,[0.05 0.20 0.65]);
drawHeading(ax,p.radar2,p,[0.75 0.32 0.02]);

text(ax,p.radar1.x,p.radar1.y-35,'R1','FontWeight','bold',...
    'HorizontalAlignment','center','Color',[0.05 0.20 0.65]);
text(ax,p.radar2.x,p.radar2.y-35,'R2','FontWeight','bold',...
    'HorizontalAlignment','center','Color',[0.75 0.32 0.02]);

% 云台中心（坐标原点）
plot(ax,0,0,'kp','MarkerSize',13,'MarkerFaceColor',[0.25 0.25 0.25]);
text(ax,0,100,'云台中心 (0,0)','HorizontalAlignment','center',...
    'FontWeight','bold','FontSize',9);

% 演示目标：雷达1局部坐标 -> 全局坐标
localTarget = p.demoTargetLocal_mm;
globalTarget = radarToGlobal(localTarget,p.radar1);
plot(ax,[p.radar1.x globalTarget(1)],[p.radar1.y globalTarget(2)],...
    'k--','LineWidth',1.2);
plot(ax,globalTarget(1),globalTarget(2),'mp',...
    'MarkerFaceColor','m','MarkerSize',11);
text(ax,globalTarget(1),globalTarget(2),...
    sprintf('  演示目标(%.0f, %.0f)',globalTarget(1),globalTarget(2)),...
    'Color','m','FontSize',8,'FontWeight','bold');

% 计算演示目标相对于云台 +Y 方向的方位角
bearing = atan2d(globalTarget(1),globalTarget(2));
plot(ax,[0 globalTarget(1)],[0 globalTarget(2)],...
    'm:','LineWidth',1.1);

% 计算覆盖统计
totalN = numel(X);
blindRatio = nnz(blind)/totalN*100;
overlapRatio = nnz(overlap)/totalN*100;

% 安装中心距离和封装安全间距的简要信息
centerDistance = hypot(p.radar2.x-p.radar1.x,p.radar2.y-p.radar1.y);

% 坐标轴和显示范围
xlim(ax,p.workspaceX_mm);
ylim(ax,p.workspaceY_mm);
xlabel(ax,'全局 X / mm（向右为正）');
ylabel(ax,'全局 Y / mm（向前为正）');
title(ax,sprintf('双 LD2450 俯视几何仿真 | FOV %.0f° | R = %.0f mm',...
    p.fov_deg,p.maxRange_mm));
set(ax,'Layer','top');

info = sprintf(['%s\n中心距：%.1f mm | 封装：%.0f x %.0f mm | 最小间隙：%.1f mm\n',...
    '栅格盲区比例：%.1f%% | 重叠比例：%.1f%%\n',...
    'R1演示目标全局坐标：(%.1f, %.1f) mm\n',...
    '目标相对云台方位角：%.2f°（右正、左负）'],...
    statusStr,centerDistance,p.packageLength_mm,p.packageWidth_mm,...
    p.minGap_mm,blindRatio,overlapRatio,...
    globalTarget(1),globalTarget(2),bearing);
set(infoText,'String',info);

legend(ax,{'盲区（未被任一雷达覆盖）','雷达1覆盖','雷达2覆盖',...
    '双雷达重叠区'},'Location','southoutside','Orientation','horizontal');
end

%% ======================== 几何与坐标函数 =======================
function [inside,range,relativeAngle] = pointsInRadarCoverage(X,Y,radar,p)
% 判断全局点是否处于雷达的二维扇形探测区域内
dx = X-radar.x;
dy = Y-radar.y;
range = hypot(dx,dy);

% yaw=0 时雷达朝全局 +Y；yaw 正值表示朝右转
heading = 90-radar.yaw;
pointAngle = atan2d(dy,dx);
relativeAngle = wrapTo180Local(pointAngle-heading);

inside = (range <= p.maxRange_mm) & ...
         (abs(relativeAngle) <= p.fov_deg/2);
end

function drawCoverage(ax,radar,p,color,faceAlpha)
% 扇形从雷达中心绘制；封装尺寸单独显示
heading = 90-radar.yaw;
angles = linspace(heading-p.fov_deg/2,heading+p.fov_deg/2,160);
arcX = radar.x + p.maxRange_mm*cosd(angles);
arcY = radar.y + p.maxRange_mm*sind(angles);
px = [radar.x arcX radar.x];
py = [radar.y arcY radar.y];
patch(ax,px,py,color,'FaceAlpha',faceAlpha,...
    'EdgeColor',color,'LineWidth',1.1);
end

function drawHeading(ax,radar,p,color)
heading = 90-radar.yaw;
len = max(100,p.packageLength_mm*2.0);
quiver(ax,radar.x,radar.y,len*cosd(heading),len*sind(heading),...
    0,'Color',color,'LineWidth',2,'MaxHeadSize',0.8);
end

function poly = radarRectangle(radar,L,W)
% 雷达局部矩形四角：x为宽度方向，y为长度/正前方方向
local = [-W/2 -L/2;
          W/2 -L/2;
          W/2  L/2;
         -W/2  L/2]';
R = yawRotation(radar.yaw);
globalPts = R*local + [radar.x;radar.y];
poly = [globalPts'; globalPts(:,1)']; %#ok<AGROW>
end

function R = yawRotation(yawDeg)
% 局部 +y 轴在全局坐标中朝向角为 90-yawDeg
% yaw正值：雷达朝全局右侧转动
c = cosd(yawDeg);
s = sind(yawDeg);
R = [c s; -s c];
end

function globalPoint = radarToGlobal(localPoint,radar)
% 雷达局部坐标转换到全局坐标
globalPoint = yawRotation(radar.yaw)*localPoint(:) + ...
              [radar.x;radar.y];
end

function angle = wrapTo180Local(angle)
% 将角度归一化到 [-180,180)
angle = mod(angle+180,360)-180;
end

function tf = polygonsIntersect(polyA,polyB)
% 分离轴定理（SAT）：判断两个凸多边形是否相交
% 输入多边形为 Nx2，末点可重复首点
A = polyA(1:end-1,:);
B = polyB(1:end-1,:);
tf = true;

polys = {A,B};
for pidx = 1:2
    poly = polys{pidx};
    n = size(poly,1);
    for i = 1:n
        j = mod(i,n)+1;
        edge = poly(j,:)-poly(i,:);
        axisVec = [-edge(2),edge(1)];
        normAxis = norm(axisVec);
        if normAxis < eps
            continue;
        end
        axisVec = axisVec/normAxis;

        projA = A*axisVec';
        projB = B*axisVec';

        % 任意一个轴上投影不重叠，则多边形不相交
        if max(projA) < min(projB) || max(projB) < min(projA)
            tf = false;
            return;
        end
    end
end
end
