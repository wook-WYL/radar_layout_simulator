function app = radar_layout_simulator(varargin)
%RADAR_LAYOUT_SIMULATOR 双 LD2450 安装布局、封装约束与探测覆盖交互仿真。
%
% 运行：
%   radar_layout_simulator
%   app = radar_layout_simulator('Visible','off');   % 自动化测试/无界面创建
%
% 坐标/模型口径（全部核心模块共用，详见 README 与 docs/01_existing_code_audit.md）：
%   - 全局 X 向右、Y 向前，单位 mm；yaw=0 朝 +Y，正值向 +X（右）旋转。
%   - 滑块/参数中的 x,y 为 44×15 mm 官方封装几何中心，用于机械约束。
%   - 唯一探测原点 = 封装前端面中心 O=C+R*[0;L/2]（默认偏移 22 mm）。
%   - P_local=R'*(P_global-O); P_global=O+R*P_local。
%   - 覆盖: minRange<=hypot(x,y)<=maxRange 且 |atan2d(x,y)|<=FOV/2。
%   - 覆盖/盲区统计只在显式 ROI 内，不是整个坐标轴或绘图窗口。
%   - 最小间隙用 SAT 判交 + 线段到线段精确最短欧氏距离，不用保守膨胀近似。

rootDir = fileparts(mfilename('fullpath'));
if isempty(rootDir), rootDir = pwd; end
addpath(rootDir);

opts = parseOptions(varargin{:});
P = radar.defaultParams();
if strcmpi(opts.InitialLayout,'recommended')
    savedFile = fullfile(rootDir,'recommended_layout.m');
    if exist(savedFile,'file')
        try
            L = recommended_layout();
            hot = struct('x',L.radar1.x,'y',L.radar1.y,'yaw',L.radar1.yaw);
            cold = struct('x',L.radar2.x,'y',L.radar2.y,'yaw',L.radar2.yaw);
            P.radar1 = hot; P.radar2 = cold;
        catch
            % 已保存推荐文件不可用时仍以任务书初值启动，不让 GUI 因此崩溃。
        end
    end
end
targetXY = P.target_mm(:);
targetXY(1) = min(max(targetXY(1),P.roiX_mm(1)),P.roiX_mm(2));
targetXY(2) = min(max(targetXY(2),P.roiY_mm(1)),P.roiY_mm(2));
P.target_mm = targetXY;

% 先初始化会在删除回调中访问的闭包状态，保证构建中途出错时 close/delete 也安全。
lastResult = [];
cruiseTimer = [];
cruiseOn = false;
cruiseT = 0;
trackResult = [];
trackIndex = 0;
trackTimer = [];
trackPlaying = false;
trackOverlay = [];
trackSerial = [];
trackCfg = track.defaultConfig();
lastSerialDetection = [];

colors = makeColorsLocal();
fontName = 'Microsoft YaHei UI';
screenSize = get(0,'ScreenSize');
figW = min(1560, screenSize(3)-60);
figH = min(932, screenSize(4)-130);
figX = max(20, round((screenSize(3)-figW)/2));
figY = max(40, round((screenSize(4)-figH)/2)-10);
fig = uifigure('Name','双 LD2450 · 安装布局与探测覆盖仿真', ...
    'NumberTitle','off','Color',colors.bg, ...
    'Position',[figX figY figW figH],'Visible',opts.Visible);
fig.CloseRequestFcn = @onCloseRequest;
fig.KeyPressFcn = @onKeyPress;

root = uigridlayout(fig,[3 1]);
root.RowHeight = {64,'1x',26};
root.ColumnWidth = {'1x'};
root.Padding = [0 0 0 0];
root.RowSpacing = 0;
root.BackgroundColor = colors.bg;

% ======================== 顶部标题栏 =====================================
header = uipanel(root,'BackgroundColor',colors.navy,'BorderType','none');
header.Layout.Row = 1;
hgrid = uigridlayout(header,[2 4]);
hgrid.RowHeight = {28,18};
hgrid.ColumnWidth = {'1x',118,126,104};
hgrid.Padding = [22 7 20 7];
hgrid.RowSpacing = 2;
hgrid.ColumnSpacing = 10;
hgrid.BackgroundColor = colors.navy;
titleLabel = uilabel(hgrid,'Text','双 LD2450 雷达布局仿真');
titleLabel.Layout.Row = 1; titleLabel.Layout.Column = 1;
titleLabel.FontSize = 22; titleLabel.FontWeight = 'bold';
titleLabel.FontColor = [0.975 0.985 1];
titleLabel.BackgroundColor = colors.navy;
subtitleLabel = uilabel(hgrid, ...
    'Text','24 GHz · 俯视二维几何 · 安装约束 / 覆盖与盲区 / 坐标换算 / 布局优化');
subtitleLabel.Layout.Row = 2; subtitleLabel.Layout.Column = 1;
subtitleLabel.FontSize = 10; subtitleLabel.FontColor = [0.66 0.76 0.89];
subtitleLabel.BackgroundColor = colors.navy;

headerButtons = uigridlayout(hgrid,[1 3]);
headerButtons.Layout.Row = [1 2];
headerButtons.Layout.Column = [2 4];
headerButtons.RowHeight = {'1x'};
headerButtons.ColumnWidth = {'1x','1x','1x'};
headerButtons.Padding = [0 8 0 8];
headerButtons.ColumnSpacing = 9;
headerButtons.BackgroundColor = colors.navy;
btnReset = uibutton(headerButtons,'Text','恢复初始','FontWeight','bold', ...
    'FontSize',10,'BackgroundColor',colors.navySoft,'FontColor',[0.92 0.96 1], ...
    'ButtonPushedFcn',@(s,e) resetLayout());
btnOptimize = uibutton(headerButtons,'Text','自动优化','FontWeight','bold', ...
    'FontSize',10,'BackgroundColor',colors.r1,'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@(s,e) optimizeAndApply());
btnExport = uibutton(headerButtons,'Text','导出结果','FontWeight','bold', ...
    'FontSize',10,'BackgroundColor',colors.good,'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@(s,e) exportSnapshot());

% ======================== 主内容区 ======================================
content = uigridlayout(root,[1 2]);
content.Layout.Row = 2;
content.ColumnWidth = {'1x',380};
content.RowHeight = {'1x'};
content.Padding = [18 14 18 14];
content.ColumnSpacing = 14;
content.BackgroundColor = colors.bg;
left = uigridlayout(content,[2 1]);
left.Layout.Row = 1; left.Layout.Column = 1;
left.ColumnWidth = {'1x'};
left.RowHeight = {98,'1x'};
left.RowSpacing = 12;
left.Padding = [0 0 0 0];
left.BackgroundColor = colors.bg;

% ---------- KPI 卡片行 ---------------------------------------------------
kpiGrid = uigridlayout(left,[1 4]);
kpiGrid.Layout.Row = 1;
kpiGrid.ColumnWidth = {'1x','1x','1x','1x'};
kpiGrid.RowHeight = {'1x'};
kpiGrid.ColumnSpacing = 12;
kpiGrid.Padding = [0 0 0 0];
kpiGrid.BackgroundColor = colors.bg;
kpi = struct();
kpi.coverage = buildKpiCard(kpiGrid,'监测 ROI 覆盖率',colors.r1,'0.00%','—');
kpi.overlap = buildKpiCard(kpiGrid,'双雷达重叠面积',colors.good,'0.00 m²','—');
kpi.blind = buildKpiCard(kpiGrid,'ROI 盲区率',colors.warn,'0.00%','—');
kpi.gap = buildKpiCard(kpiGrid,'封装最小间隙 / mm',colors.good,'0.00','—');

% ---------- 绘图卡片 -----------------------------------------------------
plotCard = uipanel(left,'BackgroundColor',colors.white,'BorderType','line', ...
    'HighlightColor',colors.border,'BorderWidth',1);
plotCard.Layout.Row = 2;
% 主绘图卡片内的坐标轴/安装细节/图例使用 normalized 手动定位；关闭旧式自动
% resize 可避免 uifigure 在首次显示时按像素锚定把它们挤到图中间。
plotCard.AutoResizeChildren = 'off';
ax = uiaxes(plotCard,'Units','normalized','Position',[0.055 0.125 0.685 0.845]);
ax.Tag = 'coverageAxes';

ui.legendPanel = uipanel(plotCard,'Units','normalized', ...
    'Position',[0.055 0.018 0.685 0.062], 'BackgroundColor',colors.white,'BorderType','none');
ui.legendGrid = uigridlayout(ui.legendPanel,[1 10]);
ui.legendGrid.RowHeight = {16};
ui.legendGrid.ColumnWidth = {14,'1x',14,'1x',14,'1x',14,'1x',14,'1x'};
ui.legendGrid.ColumnSpacing = 5;
ui.legendGrid.Padding = [0 10 0 10];
ui.legendGrid.BackgroundColor = colors.white;
% 图例文字保持短而明确，避免 grid 的首选宽度撑大其父面板。
legendSpecs = {colors.r1Only,'仅雷达1'; colors.r2Only,'仅雷达2'; ...
    colors.overlapFill,'重叠覆盖'; colors.blindFill,'ROI 盲区'; colors.roiEdge,'ROI 边界'};
for k = 1:size(legendSpecs,1)
    sw = uipanel(ui.legendGrid,'BackgroundColor',legendSpecs{k,1},'BorderType','none');
    sw.Layout.Row = 1; sw.Layout.Column = 2*k-1;
    lb = uilabel(ui.legendGrid,'Text',legendSpecs{k,2},'FontSize',9.5,'FontColor',colors.muted);
    lb.Layout.Row = 1; lb.Layout.Column = 2*k;
    lb.BackgroundColor = colors.white;
end

% 安装细节放大 + 机械摘要 + 模型口径，做成独立侧栏卡片。
ui.detailPanel = uipanel(plotCard,'Units','normalized', ...
    'Position',[0.762 0.043 0.223 0.927], 'BackgroundColor',colors.soft, ...
    'BorderType','line','HighlightColor',colors.border,'BorderWidth',1);
ui.detailPanel.AutoResizeChildren = 'off';
dg = uigridlayout(ui.detailPanel,[5 1]);
dg.RowHeight = {24,250,72,22,'1x'};
dg.ColumnWidth = {'1x'};
dg.Padding = [10 10 10 10];
dg.RowSpacing = 6;
dg.BackgroundColor = colors.soft;
detailTitle = uilabel(dg,'Text','安装细节 · 放大图','FontWeight','bold','FontSize',11,'FontColor',colors.ink);
detailTitle.Layout.Row = 1;
detailTitle.BackgroundColor = colors.soft;
insetAx = uiaxes(dg);
insetAx.Layout.Row = 2;
insetAx.Tag = 'insetAxes';
detailSummary = uilabel(dg,'Text','—','FontSize',9.5,'FontWeight','bold', ...
    'FontColor',colors.goodDark,'WordWrap','on','VerticalAlignment','top');
detailSummary.Layout.Row = 3;
detailSummary.BackgroundColor = colors.soft;
detailNoteTitle = uilabel(dg,'Text','模型口径','FontWeight','bold','FontSize',10,'FontColor',colors.ink);
detailNoteTitle.Layout.Row = 4;
detailNoteTitle.BackgroundColor = colors.soft;
detailNote = uilabel(dg, 'Text',sprintf(['探测原点 = 封装前端面中心\n' ...
    '相对封装中心前向偏移 L/2 = %.0f mm\n' ...
    'ROI 面积 %.0f m² · 栅格 %.0f mm\n' ...
    '封装 %.0f × %.0f mm · 最小间隙 %.1f mm\n' ...
    '6000/200 mm 与 120° 是仿真设定，\n不是厂家逐台保证指标。'], ...
    P.packageLength_mm/2, diff(P.roiX_mm)*diff(P.roiY_mm)/1e6, P.gridStep_mm, ...
    P.packageLength_mm,P.packageWidth_mm,P.minGap_mm), ...
    'FontSize',9,'FontColor',colors.muted,'WordWrap','on','VerticalAlignment','top');
detailNote.Layout.Row = 5;
detailNote.BackgroundColor = colors.soft;

% ---------- 右侧标签页 ---------------------------------------------------
tabGroup = uitabgroup(content);
tabGroup.Layout.Row = 1; tabGroup.Layout.Column = 2;
tabLayout = uitab(tabGroup,'Title','安装布局');
tabTarget = uitab(tabGroup,'Title','目标');
tabOptimize = uitab(tabGroup,'Title','优化');
tabTrack = uitab(tabGroup,'Title','跟踪');
tabPath = uitab(tabGroup,'Title','轨迹');
tabModel = uitab(tabGroup,'Title','说明');
tabLayout.BackgroundColor = colors.white;
tabTarget.BackgroundColor = colors.white;
tabOptimize.BackgroundColor = colors.white;
tabTrack.BackgroundColor = colors.white;
tabPath.BackgroundColor = colors.white;
tabModel.BackgroundColor = colors.white;

% ======================== 标签页 1：安装布局 =============================
g1 = uigridlayout(tabLayout,[6 1]);
g1.RowHeight = {76,208,208,88,'1x',36};
g1.ColumnWidth = {'1x'};
g1.Padding = [14 12 14 12];
g1.RowSpacing = 8;
g1.BackgroundColor = colors.white;

ui.statusPanel = uipanel(g1,'BackgroundColor',colors.goodBg,'BorderType','none');
ui.statusPanel.Layout.Row = 1;
statusGrid = uigridlayout(ui.statusPanel,[2 2]);
statusGrid.ColumnWidth = {6,'1x'};
statusGrid.RowHeight = {21,'1x'};
statusGrid.Padding = [10 7 10 7];
statusGrid.ColumnSpacing = 9;
statusGrid.RowSpacing = 2;
statusGrid.BackgroundColor = colors.goodBg;
ui.statusAccent = uipanel(statusGrid,'BackgroundColor',colors.good,'BorderType','none');
ui.statusAccent.Layout.Row = [1 2]; ui.statusAccent.Layout.Column = 1;
ui.statusTitle = uilabel(statusGrid,'Text','安装约束通过','FontWeight','bold','FontSize',11,'FontColor',colors.goodDark);
ui.statusTitle.Layout.Row = 1; ui.statusTitle.Layout.Column = 2;
ui.statusMessage = uilabel(statusGrid,'Text','—','FontSize',9.5,'FontColor',colors.goodDark,'WordWrap','on');
ui.statusMessage.Layout.Row = 2; ui.statusMessage.Layout.Column = 2;

controls = struct();
buildPoseGroup(g1,'雷达 1  ·  封装中心与安装偏航',colors.r1,1);
buildPoseGroup(g1,'雷达 2  ·  封装中心与安装偏航',colors.r2,2);

poseButtons = uigridlayout(g1,[1 2]);
poseButtons.Layout.Row = 6;
poseButtons.ColumnWidth = {'1x','1x'};
poseButtons.RowHeight = {'1x'};
poseButtons.Padding = [0 0 0 0];
poseButtons.ColumnSpacing = 8;
poseButtons.BackgroundColor = colors.white;
btnResetTab = uibutton(poseButtons,'Text','恢复任务书初始布局','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor',colors.soft,'FontColor',colors.ink,'ButtonPushedFcn',@(s,e) resetLayout());
btnLoadSaved = uibutton(poseButtons,'Text','载入已保存推荐','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor',[0.91 0.955 0.99],'FontColor',colors.r1Dark,'ButtonPushedFcn',@(s,e) loadSavedRecommendation());

hintPanel = uipanel(g1,'BackgroundColor',colors.soft,'BorderType','line','HighlightColor',colors.border);
hintPanel.Layout.Row = 4;
hg = uigridlayout(hintPanel,[2 1]);
hg.RowHeight = {21,'1x'};
hg.Padding = [12 7 12 7];
hg.RowSpacing = 2;
hg.BackgroundColor = colors.soft;
hintTitle = uilabel(hg,'Text','机械约束同时检查','FontWeight','bold','FontSize',10,'FontColor',colors.ink);
hintTitle.Layout.Row = 1; hintTitle.BackgroundColor = colors.soft;
hintBody = uilabel(hg,'Text',sprintf(['硬约束：无碰撞、真实间隙≥%.0f mm、四顶点在底板内、yaw合法。\n' ...
    '优化候选另需距板边≥%.0f mm；非法显示红框/原因，图形仍更新。'],P.minGap_mm,P.search.minBoardMargin_mm), ...
    'FontSize',9,'FontColor',colors.muted,'WordWrap','on','VerticalAlignment','top');
hintBody.Layout.Row = 2; hintBody.BackgroundColor = colors.soft;

% ======================== 标签页 2：目标与换算 ===========================
g2 = uigridlayout(tabTarget,[2 1]);
g2.RowHeight = {168,'1x'};
g2.ColumnWidth = {'1x'};
g2.Padding = [14 12 14 12];
g2.RowSpacing = 8;
g2.BackgroundColor = colors.white;

targetPanel = uipanel(g2,'BackgroundColor',colors.white,'BorderType','line', ...
    'HighlightColor',colors.border,'BorderWidth',1);
targetPanel.Layout.Row = 1;
tg = uigridlayout(targetPanel,[4 4]);
tg.RowHeight = {24,38,38,34};
tg.ColumnWidth = {66,'1x',82,24};
tg.Padding = [12 8 12 8];
tg.ColumnSpacing = 6;
tg.RowSpacing = 5;
tg.BackgroundColor = colors.white;
tTitle = uilabel(tg,'Text','动态目标 · 全局坐标（mm）','FontWeight','bold','FontSize',11,'FontColor',colors.ink);
tTitle.Layout.Row = 1; tTitle.Layout.Column = [1 4]; tTitle.BackgroundColor = colors.white;

tLabelX = uilabel(tg,'Text','X / mm','FontSize',10,'FontColor',colors.muted);
tLabelX.Layout.Row = 2; tLabelX.Layout.Column = 1; tLabelX.BackgroundColor = colors.white;
ui.target.sliderX = uislider(tg,'Limits',P.roiX_mm,'Value',targetXY(1),'MajorTicks',[],'MinorTicks',[], ...
    'ValueChangingFcn',@(s,e) targetSliderChanged(),'ValueChangedFcn',@(s,e) targetSliderChanged());
ui.target.sliderX.Layout.Row = 2; ui.target.sliderX.Layout.Column = 2;
ui.target.fieldX = uieditfield(tg,'numeric','Limits',P.roiX_mm,'Value',targetXY(1), ...
    'ValueDisplayFormat','%.1f','HorizontalAlignment','right','ValueChangedFcn',@(s,e) targetFieldChanged());
ui.target.fieldX.Layout.Row = 2; ui.target.fieldX.Layout.Column = 3;
tUnitX = uilabel(tg,'Text','mm','FontSize',9,'FontColor',colors.muted,'HorizontalAlignment','center');
tUnitX.Layout.Row = 2; tUnitX.Layout.Column = 4; tUnitX.BackgroundColor = colors.white;

tLabelY = uilabel(tg,'Text','Y / mm','FontSize',10,'FontColor',colors.muted);
tLabelY.Layout.Row = 3; tLabelY.Layout.Column = 1; tLabelY.BackgroundColor = colors.white;
ui.target.sliderY = uislider(tg,'Limits',P.roiY_mm,'Value',targetXY(2),'MajorTicks',[],'MinorTicks',[], ...
    'ValueChangingFcn',@(s,e) targetSliderChanged(),'ValueChangedFcn',@(s,e) targetSliderChanged());
ui.target.sliderY.Layout.Row = 3; ui.target.sliderY.Layout.Column = 2;
ui.target.fieldY = uieditfield(tg,'numeric','Limits',P.roiY_mm,'Value',targetXY(2), ...
    'ValueDisplayFormat','%.1f','HorizontalAlignment','right','ValueChangedFcn',@(s,e) targetFieldChanged());
ui.target.fieldY.Layout.Row = 3; ui.target.fieldY.Layout.Column = 3;
tUnitY = uilabel(tg,'Text','mm','FontSize',9,'FontColor',colors.muted,'HorizontalAlignment','center');
tUnitY.Layout.Row = 3; tUnitY.Layout.Column = 4; tUnitY.BackgroundColor = colors.white;

targetButtons = uigridlayout(tg,[1 5]);
targetButtons.Layout.Row = 4; targetButtons.Layout.Column = [1 4];
targetButtons.RowHeight = {'1x'}; targetButtons.ColumnWidth = {'1x','1x','1x','1x','1.15x'};
targetButtons.Padding = [0 0 0 0]; targetButtons.ColumnSpacing = 5;
targetButtons.BackgroundColor = colors.white;
uibutton(targetButtons,'Text','重叠区','FontSize',9,'ButtonPushedFcn',@(s,e) applyPreset('overlap'));
uibutton(targetButtons,'Text','盲区','FontSize',9,'ButtonPushedFcn',@(s,e) applyPreset('blind'));
uibutton(targetButtons,'Text','仅 R1','FontSize',9,'ButtonPushedFcn',@(s,e) applyPreset('r1only'));
uibutton(targetButtons,'Text','仅 R2','FontSize',9,'ButtonPushedFcn',@(s,e) applyPreset('r2only'));
ui.target.cruiseButton = uibutton(targetButtons,'Text','开始巡航','FontSize',9,'FontWeight','bold', ...
    'BackgroundColor',[0.91 0.95 0.99],'FontColor',colors.r1Dark,'ButtonPushedFcn',@(s,e) toggleCruise());

ui.targetResults = uipanel(g2,'BackgroundColor',colors.white,'BorderType','line', ...
    'HighlightColor',colors.border,'BorderWidth',1);
ui.targetResults.Layout.Row = 2;
rg = uigridlayout(ui.targetResults,[5 2]);
rg.RowHeight = {24,128,54,28,'1x'};
rg.ColumnWidth = {'1x','1x'};
rg.Padding = [12 10 12 10];
rg.RowSpacing = 6;
rg.ColumnSpacing = 8;
rg.BackgroundColor = colors.white;
rTitle = uilabel(rg,'Text','局部读数、回算全局与双雷达一致性','FontWeight','bold','FontSize',11,'FontColor',colors.ink);
rTitle.Layout.Row = 1; rTitle.Layout.Column = [1 2]; rTitle.BackgroundColor = colors.white;
ui.targetCards(1) = buildTargetCard(rg,1,colors.r1,'雷达 1');
ui.targetCards(2) = buildTargetCard(rg,2,colors.r2,'雷达 2');
ui.dualSummary = uilabel(rg,'Text','—','FontSize',10,'FontWeight','bold','FontColor',colors.ink,'WordWrap','on','VerticalAlignment','center');
ui.dualSummary.Layout.Row = 3; ui.dualSummary.Layout.Column = [1 2]; ui.dualSummary.BackgroundColor = colors.white;
ui.bearingLabel = uilabel(rg,'Text','云台水平方位角  —','FontSize',10.5,'FontWeight','bold','FontColor',colors.purple);
ui.bearingLabel.Layout.Row = 4; ui.bearingLabel.Layout.Column = [1 2]; ui.bearingLabel.BackgroundColor = colors.white;
ui.targetNote = uilabel(rg,'Text',sprintf(['局部读数相对各自的探测原点（封装前端面中心，较封装中心前移 %.0f mm）。\n' ...
    '角度=atan2d(x_local,y_local)，右正左负；点按钮“重叠区/盲区/仅 R1/仅 R2”会从当前分类栅格中自动选一个代表点。'], ...
    P.packageLength_mm/2), 'FontSize',9,'FontColor',colors.muted,'WordWrap','on','VerticalAlignment','top');
ui.targetNote.Layout.Row = 5; ui.targetNote.Layout.Column = [1 2]; ui.targetNote.BackgroundColor = colors.white;

% ======================== 标签页 3：自动优化 =============================
g3 = uigridlayout(tabOptimize,[6 1]);
g3.RowHeight = {22,72,42,74,38,'1x'};
g3.ColumnWidth = {'1x'};
g3.Padding = [14 12 14 12];
g3.RowSpacing = 8;
g3.BackgroundColor = colors.white;
wTitle = uilabel(g3,'Text','布局评价权重（可配置）','FontWeight','bold','FontSize',11.5,'FontColor',colors.ink);
wTitle.Layout.Row = 1; wTitle.BackgroundColor = colors.white;
wPanel = uipanel(g3,'BackgroundColor',colors.soft,'BorderType','line','HighlightColor',colors.border);
wPanel.Layout.Row = 2;
wg = uigridlayout(wPanel,[2 3]);
wg.RowHeight = {20,34}; wg.ColumnWidth = {'1x','1x','1x'};
wg.Padding = [10 8 10 8]; wg.ColumnSpacing = 8; wg.RowSpacing = 2; wg.BackgroundColor = colors.soft;
wl1 = uilabel(wg,'Text','覆盖权重 w1','FontSize',9.5,'FontColor',colors.muted,'HorizontalAlignment','center');
wl1.Layout.Row = 1; wl1.Layout.Column = 1; wl1.BackgroundColor = colors.soft;
wl2 = uilabel(wg,'Text','盲区惩罚 w2','FontSize',9.5,'FontColor',colors.muted,'HorizontalAlignment','center');
wl2.Layout.Row = 1; wl2.Layout.Column = 2; wl2.BackgroundColor = colors.soft;
wl3 = uilabel(wg,'Text','有效重叠 w3','FontSize',9.5,'FontColor',colors.muted,'HorizontalAlignment','center');
wl3.Layout.Row = 1; wl3.Layout.Column = 3; wl3.BackgroundColor = colors.soft;
ui.weights(1) = uieditfield(wg,'numeric','Limits',[0 10],'Value',P.weights.coverage, ...
    'ValueDisplayFormat','%.2f','HorizontalAlignment','center','ValueChangedFcn',@(s,e) weightsChanged());
ui.weights(1).Layout.Row = 2; ui.weights(1).Layout.Column = 1;
ui.weights(2) = uieditfield(wg,'numeric','Limits',[0 10],'Value',P.weights.blind, ...
    'ValueDisplayFormat','%.2f','HorizontalAlignment','center','ValueChangedFcn',@(s,e) weightsChanged());
ui.weights(2).Layout.Row = 2; ui.weights(2).Layout.Column = 2;
ui.weights(3) = uieditfield(wg,'numeric','Limits',[0 10],'Value',P.weights.usefulOverlap, ...
    'ValueDisplayFormat','%.2f','HorizontalAlignment','center','ValueChangedFcn',@(s,e) weightsChanged());
ui.weights(3).Layout.Row = 2; ui.weights(3).Layout.Column = 3;
ui.formulaLabel = uilabel(g3,'Text','—','FontSize',10,'FontColor',colors.r1Dark,'WordWrap','on');
ui.formulaLabel.Layout.Row = 3; ui.formulaLabel.BackgroundColor = colors.white;

optButtons = uigridlayout(g3,[2 2]);
optButtons.Layout.Row = 4;
optButtons.RowHeight = {36,32}; optButtons.ColumnWidth = {'1x','1x'};
optButtons.Padding = [0 0 0 0]; optButtons.RowSpacing = 6; optButtons.ColumnSpacing = 8;
optButtons.BackgroundColor = colors.white;
btnRunOpt = uibutton(optButtons,'Text','自动优化并应用','FontWeight','bold','FontSize',11, ...
    'BackgroundColor',colors.r1,'FontColor',[1 1 1],'ButtonPushedFcn',@(s,e) optimizeAndApply());
btnRunOpt.Layout.Row = 1; btnRunOpt.Layout.Column = [1 2];
btnSave = uibutton(optButtons,'Text','保存推荐参数','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor',colors.goodBg,'FontColor',colors.goodDark,'ButtonPushedFcn',@(s,e) saveLastRecommendation());
btnSave.Layout.Row = 2; btnSave.Layout.Column = 1;
btnLoad = uibutton(optButtons,'Text','载入已保存','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor',[0.91 0.95 0.99],'FontColor',colors.r1Dark,'ButtonPushedFcn',@(s,e) loadSavedRecommendation());
btnLoad.Layout.Row = 2; btnLoad.Layout.Column = 2;
ui.optNotice = uilabel(g3,'Text','优化器只接受无碰撞、间隙达标、底板内且留>=5 mm装配余量、偏航合法的候选。','FontSize',9,'FontColor',colors.muted,'WordWrap','on');
ui.optNotice.Layout.Row = 5; ui.optNotice.BackgroundColor = colors.white;

optSummaryPanel = uipanel(g3,'BackgroundColor',colors.white,'BorderType','line', ...
    'HighlightColor',colors.border,'BorderWidth',1);
optSummaryPanel.Layout.Row = 6;
osg = uigridlayout(optSummaryPanel,[2 1]);
osg.RowHeight = {24,'1x'}; osg.ColumnWidth = {'1x'};
osg.Padding = [12 10 12 10]; osg.RowSpacing = 6; osg.BackgroundColor = colors.white;
osTitle = uilabel(osg,'Text','优化结果与评价依据','FontWeight','bold','FontSize',10.5,'FontColor',colors.ink);
osTitle.Layout.Row = 1; osTitle.BackgroundColor = colors.white;
ui.optSummary = uilabel(osg,'Text',sprintf(['尚未在本会话运行自动优化。\n\n' ...
    '点击“自动优化并应用”后，搜索分三步：\n' ...
    '  ① 外展/内聚两种对称族粗搜（位置/偏航离散遍历，先过滤机械约束）\n' ...
    '  ② 取评分靠前且互有差异的种子，做六自由度坐标模式精修\n' ...
    '  ③ 所有精修候选回到最终统计栅格复评，应用最高分合法布局\n\n' ...
    '默认权重更重视整体覆盖与盲区，只给优先走廊内的有效重叠较小权重。\n' ...
    '要强调覆盖率，可把 w3 设小；结果会随权重改变，这是工程取舍，不是唯一真值。']), ...
    'FontSize',9.5,'FontColor',colors.ink,'WordWrap','on','VerticalAlignment','top');
ui.optSummary.Layout.Row = 2; ui.optSummary.BackgroundColor = colors.white;

% ======================== 标签页 4：跟踪与串口 ===========================
gt = uigridlayout(tabTrack,[7 1]);
gt.RowHeight = {36,34,28,64,204,'1x',68};
gt.ColumnWidth = {'1x'};
gt.Padding = [14 12 14 12];
gt.RowSpacing = 8;
gt.BackgroundColor = colors.white;

trackButtons = uigridlayout(gt,[1 3]);
trackButtons.RowHeight = {'1x'};
trackButtons.ColumnWidth = {'1.35x','1x','1x'};
trackButtons.Padding = [0 0 0 0];
trackButtons.ColumnSpacing = 6;
trackButtons.BackgroundColor = colors.white;
ui.trackBtnRun = uibutton(trackButtons,'Text','运行跟踪仿真','FontWeight','bold','FontSize',10, ...
    'BackgroundColor',colors.r1,'FontColor',[1 1 1],'ButtonPushedFcn',@(s,e) runTrackingSimulation());
ui.trackBtnPause = uibutton(trackButtons,'Text','暂停回放','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor',colors.soft,'FontColor',colors.ink,'Enable','off', ...
    'ButtonPushedFcn',@(s,e) toggleTrackingPlayback());
ui.trackBtnExport = uibutton(trackButtons,'Text','导出日志','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor',colors.goodBg,'FontColor',colors.goodDark,'Enable','off', ...
    'ButtonPushedFcn',@(s,e) exportTrackingLog());

serialBar = uigridlayout(gt,[1 4]);
serialBar.Layout.Row = 2;
serialBar.RowHeight = {'1x'};
serialBar.ColumnWidth = {'fit',76,'fit','1x'};
serialBar.Padding = [2 0 2 0];
serialBar.ColumnSpacing = 6;
serialBar.BackgroundColor = colors.white;
ui.track.serialEnable = uicheckbox(serialBar,'Text','物理串口发送','Value',false, ...
    'FontSize',9.3,'FontColor',colors.ink,'ValueChangedFcn',@(s,e) serialSettingsChanged());
ui.track.serialPort = uieditfield(serialBar,'text','Value','COM3','FontSize',9.3, ...
    'HorizontalAlignment','center','ValueChangedFcn',@(s,e) serialSettingsChanged());
ui.trackSerialDetectBtn = uibutton(serialBar,'Text','检测端口','FontSize',9, ...
    'BackgroundColor',colors.soft,'FontColor',colors.ink,'ButtonPushedFcn',@(s,e) refreshSerialPorts());
ui.track.serialStatus = uilabel(serialBar,'Text','仅虚拟（默认）','FontSize',8.5, ...
    'FontColor',colors.muted,'HorizontalAlignment','left','WordWrap','on');

handshakeBar = uigridlayout(gt,[1 4]);
handshakeBar.Layout.Row = 3;
handshakeBar.RowHeight = {'1x'};
handshakeBar.ColumnWidth = {'fit','fit','fit',58};
handshakeBar.Padding = [2 0 2 0];
handshakeBar.ColumnSpacing = 5;
handshakeBar.BackgroundColor = colors.white;
ui.track.dtrCheck = uicheckbox(handshakeBar,'Text','释放DTR','Value',true,'FontSize',8.8, ...
    'FontColor',colors.ink,'Tooltip','打开串口后先setDTR(false)释放NRST；默认开');
ui.track.rtsCheck = uicheckbox(handshakeBar,'Text','释放RTS','Value',true,'FontSize',8.8, ...
    'FontColor',colors.ink,'Tooltip','DTR释放后setRTS(false)让BOOT0归位；默认开');
hsLabel = uilabel(handshakeBar,'Text','启动等待s','FontSize',8.5,'FontColor',colors.muted);
ui.track.bootDelay = uieditfield(handshakeBar,'numeric','Value',1.5,'Limits',[0 10], ...
    'ValueDisplayFormat','%.1f','HorizontalAlignment','center','FontSize',8.5, ...
    'Tooltip','释放DTR/RTS后等待固件启动并flush；默认1.5s，0=不等待');

ui.trackStatusPanel = uipanel(gt,'BackgroundColor',colors.soft,'BorderType','line', ...
    'HighlightColor',colors.border,'BorderWidth',1);
ui.trackStatusPanel.Layout.Row = 4;
tsg = uigridlayout(ui.trackStatusPanel,[2 1]);
tsg.RowHeight = {21,'1x'}; tsg.ColumnWidth = {'1x'};
tsg.Padding = [10 6 10 6]; tsg.RowSpacing = 1; tsg.BackgroundColor = colors.soft;
ui.trackStatusTitle = uilabel(tsg,'Text','等待仿真','FontWeight','bold','FontSize',11,'FontColor',colors.r1Dark);
ui.trackStatusTitle.Layout.Row = 1; ui.trackStatusTitle.BackgroundColor = colors.soft;
ui.trackStatusMessage = uilabel(tsg,'Text','用当前双雷达布局运行10 Hz官方串口帧→Kalman跟踪→270°舵机闭环。', ...
    'FontSize',9.3,'FontColor',colors.muted,'WordWrap','on');
ui.trackStatusMessage.Layout.Row = 2; ui.trackStatusMessage.BackgroundColor = colors.soft;

ui.trackAx = uiaxes(gt);
ui.trackAx.Layout.Row = 5;
ui.trackAx.Tag = 'trackingAxes';

ui.trackInfoPanel = uipanel(gt,'BackgroundColor',colors.white,'BorderType','line', ...
    'HighlightColor',colors.border,'BorderWidth',1);
ui.trackInfoPanel.Layout.Row = 6;
tig = uigridlayout(ui.trackInfoPanel,[2 1]);
tig.RowHeight = {23,'1x'}; tig.ColumnWidth = {'1x'};
tig.Padding = [12 8 12 8]; tig.RowSpacing = 5; tig.BackgroundColor = colors.white;
trackInfoTitle = uilabel(tig,'Text','跟踪与云台控制状态','FontWeight','bold','FontSize',10.5,'FontColor',colors.ink);
trackInfoTitle.Layout.Row = 1; trackInfoTitle.BackgroundColor = colors.white;
ui.trackInfo = uilabel(tig,'Text','尚未运行。请点击“运行跟踪仿真”。','FontSize',9.3,'FontColor',colors.ink, ...
    'WordWrap','on','VerticalAlignment','top');
ui.trackInfo.Layout.Row = 2; ui.trackInfo.BackgroundColor = colors.white;

ui.trackNote = uilabel(gt,'Text',sprintf(['算法链：LD2450 官方30字节帧（AA FF 03 00 … 55 CC，10 Hz，符号位编码）→ 流式解析 → 双雷达局部→全局 → ' ...
    'CV Kalman + 马氏门限/融合 → 提前 %.2f s预测 → 270°舵机限幅/限速 → A5 5A PAN_SET + CRC16。' ...
    '\n每次运行在可调包络内随机生成路径并记录seed；默认仅虚拟闭环，不访问任何串口。勾选“物理串口发送”才打开所选COM并实时发送同一命令帧。'], ...
    trackCfg.gimbal.lookahead_s), ...
    'FontSize',9,'FontColor',colors.muted,'WordWrap','on','VerticalAlignment','top');
ui.trackNote.Layout.Row = 7; ui.trackNote.BackgroundColor = colors.white;

% ======================== 标签页 5：随机轨迹参数（v4） ====================
gp = uigridlayout(tabPath,[5 1]);
gp.RowHeight = {26,62,'1x',150,38};
gp.ColumnWidth = {'1x'};
gp.Padding = [14 12 14 12];
gp.RowSpacing = 8;
gp.BackgroundColor = colors.white;
pathTitle = uilabel(gp,'Text','随机轨迹参数 · 放大后可调','FontWeight','bold','FontSize',12,'FontColor',colors.ink);
pathTitle.Layout.Row = 1; pathTitle.BackgroundColor = colors.white;
pathHint = uilabel(gp,'Text',sprintf(['随机轨迹在下方矩形包络内生成：中心/幅值/角频率/相位仍每次随机，给定seed可复现。' ...
    '\n默认包络 X[-2800,2800] × Y[600,4500] mm，是 v3 小轨迹的约1.9倍宽；速度倍率默认0.70。包络必须完全在ROI内。']), ...
    'FontSize',9.2,'FontColor',colors.muted,'WordWrap','on','VerticalAlignment','top');
pathHint.Layout.Row = 2; pathHint.BackgroundColor = colors.white;

pathParamPanel = uipanel(gp,'BackgroundColor',colors.soft,'BorderType','line','HighlightColor',colors.border);
pathParamPanel.Layout.Row = 3;
pg = uigridlayout(pathParamPanel,[6 4]);
pg.RowHeight = {39,39,39,39,39,39};
pg.ColumnWidth = {94,'1x',82,34};
pg.Padding = [10 7 10 8];
pg.ColumnSpacing = 6;
pg.RowSpacing = 3;
pg.BackgroundColor = colors.soft;
ui.pathControls = struct();
pathKeys = {'cx','cy','halfW','halfH','speed','seed'};
pathLabels = {'包络中心 X','包络中心 Y','X 半宽','Y 半高','速度倍率','固定随机种子'};
pathUnits = {'mm','mm','mm','mm','×',''};
cxLim = [P.roiX_mm(1)+200, P.roiX_mm(2)-200];
cyLim = [P.roiY_mm(1)+200, P.roiY_mm(2)-200];
hxMax0 = min(0-P.roiX_mm(1), P.roiX_mm(2)-0);
hyMax0 = min(mean(P.roiY_mm)-P.roiY_mm(1), P.roiY_mm(2)-mean(P.roiY_mm));
pathLimits = {cxLim, cyLim, [200 hxMax0], [200 hyMax0], [0.2 2.0], [0 2147483646]};
pathVals = [mean(trackCfg.pathEnvelopeX_mm), mean(trackCfg.pathEnvelopeY_mm), ...
    diff(trackCfg.pathEnvelopeX_mm)/2, diff(trackCfg.pathEnvelopeY_mm)/2, ...
    trackCfg.pathSpeedScale, 0];
for jj = 1:numel(pathKeys)
    key = pathKeys{jj};
    lab = uilabel(pg,'Text',pathLabels{jj},'FontSize',9.5,'FontColor',colors.ink);
    lab.Layout.Row = jj; lab.Layout.Column = 1; lab.BackgroundColor = colors.soft;
    spec = struct('limits',pathLimits{jj},'hasSlider',jj<=5);
    if jj <= 5
        if jj == 5
            fmt = '%.2f';
        else
            fmt = '%.0f';
        end
        sl = uislider(pg,'Limits',pathLimits{jj},'Value',pathVals(jj), ...
            'MajorTicks',[],'MinorTicks',[],'FontSize',8, ...
            'ValueChangingFcn',@(s,e) pathSliderChanged(key), ...
            'ValueChangedFcn',@(s,e) pathSliderChanged(key));
        sl.Layout.Row = jj; sl.Layout.Column = 2;
        spec.slider = sl;
        fld = uieditfield(pg,'numeric','Limits',pathLimits{jj},'Value',pathVals(jj), ...
            'ValueDisplayFormat',fmt,'HorizontalAlignment','right', ...
            'ValueChangedFcn',@(s,e) pathFieldChanged(key));
        fld.Layout.Row = jj; fld.Layout.Column = 3;
        spec.field = fld;
        unitText = uilabel(pg,'Text',pathUnits{jj},'FontSize',9,'FontColor',colors.muted,'HorizontalAlignment','center');
        unitText.Layout.Row = jj; unitText.Layout.Column = 4; unitText.BackgroundColor = colors.soft;
    else
        % 固定随机种子 =0 自动；非0可复现；数字可能很大，输入域横跨中间两列。
        fld = uieditfield(pg,'numeric','Limits',pathLimits{jj},'Value',pathVals(jj), ...
            'ValueDisplayFormat','%.0f','HorizontalAlignment','left', ...
            'ValueChangedFcn',@(s,e) pathFieldChanged(key));
        fld.Layout.Row = jj; fld.Layout.Column = [2 4]; spec.field = fld;
    end
    ui.pathControls.(key) = spec;
end

pathSumPanel = uipanel(gp,'BackgroundColor',colors.soft,'BorderType','line','HighlightColor',colors.border);
pathSumPanel.Layout.Row = 4;
psg = uigridlayout(pathSumPanel,[2 1]);
psg.RowHeight = {20,'1x'}; psg.ColumnWidth = {'1x'};
psg.Padding = [10 6 10 6]; psg.RowSpacing = 2; psg.BackgroundColor = colors.soft;
psTitle = uilabel(psg,'Text','当前随机轨迹参数预览（在ROI内）','FontWeight','bold','FontSize',9.5,'FontColor',colors.ink);
psTitle.Layout.Row = 1; psTitle.BackgroundColor = colors.soft;
ui.pathSummary = uilabel(psg,'Text','','FontSize',8.9,'FontColor',colors.ink,'WordWrap','on','VerticalAlignment','top');
ui.pathSummary.Layout.Row = 2; ui.pathSummary.BackgroundColor = colors.soft;

pathButtons = uigridlayout(gp,[1 2]);
pathButtons.Layout.Row = 5;
pathButtons.RowHeight = {'1x'};
pathButtons.ColumnWidth = {'1.25x','1x'};
pathButtons.Padding = [0 0 0 0];
pathButtons.ColumnSpacing = 8;
pathButtons.BackgroundColor = colors.white;
ui.pathBtnRun = uibutton(pathButtons,'Text','应用参数并运行仿真','FontWeight','bold','FontSize',10, ...
    'BackgroundColor',colors.r1,'FontColor',[1 1 1],'ButtonPushedFcn',@(s,e) applyPathAndRun());
ui.pathBtnReset = uibutton(pathButtons,'Text','恢复默认随机轨迹','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor',colors.soft,'FontColor',colors.ink,'ButtonPushedFcn',@(s,e) resetPathControls());

setPathControlsFromCfg();
updatePathSummary();

% ======================== 标签页 6：模型说明 =============================
g4 = uigridlayout(tabModel,[1 1]);
g4.Padding = [14 12 14 12];
g4.BackgroundColor = colors.white;
modelText = uitextarea(g4,'Editable','off','FontName',fontName,'FontSize',10.5, ...
    'Value',sprintf(['模型口径与使用边界（v4.2，官方模组 %.0f×%.0f mm）\n\n' ...
    '1) 全局/局部坐标\n' ...
    '   全局 X 向右、Y 向前；局部 x 向右、y 向前。yaw=0 朝 +Y，正值表示向全局右侧（+X）旋转。\n' ...
    '   旋转矩阵 R=[cos(yaw) sin(yaw); -sin(yaw) cos(yaw)]。\n\n' ...
    '2) 探测原点（全工具唯一）\n' ...
    '   滑块和推荐参数中的 x,y 是封装几何中心（用于碰撞/间隙/边界）。\n' ...
    '   探测原点 O = C + R*[0; L/2]，即封装前端面中心；默认 L=%.0f mm，偏移 %.0f mm。\n' ...
    '   P_local = R''*(P_global-O)，P_global = O + R*P_local。扇区判定、绘图、统计全部从 O 出发。\n\n' ...
    '3) 探测扇形与面积\n' ...
    '   判定：minRange<=hypot(x,y)<=maxRange 且 |atan2d(x,y)|<=FOV/2（边界含 1e-9 容差）。\n' ...
    '   默认 FOV=120°、minRange=200 mm、maxRange=6000 mm，均为仿真初值而非厂家逐台保证。\n' ...
    '   覆盖统计只在显式 ROI 内且分母为 ROI 面积；坐标轴视野不参与面积分母。\n' ...
    '   面积由统一栅格数值积分（默认 %.0f mm），输出覆盖/重叠/盲区面积与比例，并做过 20/10 mm 收敛检查。\n' ...
    '   v3 ROI：radar.optimizeROI 在必须包含优先走廊、四角水平方位在270°舵机可达范围、覆盖率>=98.5%的候选里，最大化实际覆盖面积（而非比例）；默认稳定解为8000×5000mm=40m²。\n\n' ...
    '4) 机械约束\n' ...
    '   封装按官方 %.0f×%.0f mm 旋转矩形建模；SAT 判相交/接触；未相交时对 4×4 边对求精确最短欧氏距离，得到真实间隙。\n' ...
    '   初始 minGap=5 mm；板边界默认 X[-350,350]、Y[-300,300] mm；偏航允许范围 [-180,180]°。\n' ...
    '   红色边框 + 红色状态卡片表示非法布局，仍会绘制几何以帮助定位问题。\n\n' ...
    '5) 自动布局\n' ...
    '   Score = w1*CoverageRatio - w2*BlindRatio + w3*UsefulOverlapRatio。\n' ...
    '   CoverageRatio=ROI 并集覆盖/ROI；BlindRatio=ROI 盲区/ROI；\n' ...
    '   UsefulOverlapRatio=优先走廊（X[-1500,1500], Y[1000,5000] mm）内重叠/优先区面积，避免鼓励整个视野盲目重叠。\n' ...
    '   默认 w=[0.65,0.25,0.10]，可配置；优化同时遍历外展/内聚两种对称族，再做六自由度精修。\n' ...
    '   自动优化仅接受合法且距板边>=5 mm装配余量的候选；这只是推荐偏好，validateLayout硬判仍是不得越界。\n\n' ...
    '6) LD2450 坐标适配\n' ...
    '   默认 X 正值=面向正前方时右侧、Y 正值=前方；若实测镜像，改 P.protocol.xSign 或 ySign（±1），所有下游统一适配。\n' ...
    '   串口原始坐标使用“最高位=正/负”的符号位风格编码，不是普通补码；原始X/Y先还原为整数mm，再用xSign/ySign适配。\n' ...
    '   官方上报协议V1.03：AA FF 03 00 + 3×8字节目标槽 + 55 CC，共30字节、10 Hz上报、无CRC；槽全零表示无目标。\n' ...
    '   本v3已实现编码/解码/流式重同步；仿真生成原始帧而非直接喂坐标给跟踪器。\n\n' ...
    '7) 目标跟踪与云台\n' ...
    '   全局坐标CV Kalman[x y vx vy]；马氏门限剔除离群，同帧两雷达观测按融合半径合并，Joseph形式更新协方差。\n' ...
    '   无观测时仅预测滑行，连续丢失超过10帧撤销航迹。控制使用估计速度外推0.18s，轴承角经方位->270°行程(中位135°)映射。\n' ...
    '   行程限幅[-135,135]°并默认180°/s限速；Y平面方位舵机命令帧A5 5A...CRC16，经虚拟下位机ACK回环。当前不含俯仰舵机/PID。\n' ...
    '   v3：每次仿真随机生成平滑路径并记录seed；回放时左侧大图叠加灰真值/紫估计/青预测实时点位；可选物理串口发送(默认关闭，无硬件不访问COM，失败自动回退仅虚拟)。\n' ...
    '   v4：随机路径范围放大到默认包络X[-2800,2800]×Y[600,4500]mm；新增“轨迹”页可调包络中心X/Y、X半宽、Y半高、速度倍率、固定seed(0自动)，实时预览随机轨迹最大范围；默认速度倍率0.70以保持大范围跟踪精度。\n' ...
    '   v4.1：串口检测合并serialportlist available/all、Windows SERIALCOMM注册表与PnP设备信息；USB/实际串口(如COM11)优先于ELTIMA等虚拟COM，不再盲取第一个COM；状态/页脚显示已选与候选，tooltip列出排序分数/分类/依据。\n' ...
    '   v4.2：真实串口打开后按先DTR false、后RTS false释放（防止DTR→NRST/RTS→BOOT0自动复位锁死）；flush→等待1.5s→再flush后才允许首帧；跟踪页可勾选释放DTR/RTS并调启动等待，打开失败仍回退仅虚拟。\n\n' ...
    '8) 不含的物理效应\n' ...
    '   二维俯视模型不计算 70° 垂直视场、高度、遮挡、多径、RCS、雨雾/温度/震动、探测概率与虚警；不替代加工前实测和云台标定。'], ...
    P.packageLength_mm,P.packageWidth_mm,P.packageLength_mm,P.packageLength_mm/2, ...
    P.gridStep_mm,P.packageLength_mm,P.packageWidth_mm));
modelText.Layout.Row = 1; modelText.Layout.Column = 1;

% ======================== 页脚 ==========================================
footer = uipanel(root,'BackgroundColor',colors.navy,'BorderType','none');
footer.Layout.Row = 3;
fg = uigridlayout(footer,[1 2]);
fg.ColumnWidth = {'1x','fit'}; fg.RowHeight = {'1x'};
fg.Padding = [18 0 18 0]; fg.ColumnSpacing = 12; fg.BackgroundColor = colors.navy;
ui.footerLeft = uilabel(fg,'Text',sprintf('v4.2  ·  前端面中心为统一探测原点（偏移 %.0f mm）  ·  面积口径：显式 ROI + %.0f mm 栅格',P.packageLength_mm/2,P.gridStep_mm), ...
    'FontSize',9,'FontColor',[0.74 0.81 0.90]);
ui.footerLeft.Layout.Column = 1; ui.footerLeft.BackgroundColor = colors.navy;
ui.footerStatus = uilabel(fg,'Text','就绪','FontSize',9,'FontColor',[0.62 0.90 0.80],'HorizontalAlignment','right');
ui.footerStatus.Layout.Column = 2; ui.footerStatus.BackgroundColor = colors.navy;

% UIFigure 本身没有 DefaultFontName 属性；在控件创建后统一设置支持字体属性的组件。
try
    fontObjects = findall(fig,'-property','FontName');
    set(fontObjects,'FontName',fontName);
catch
end

% ======================== 运行状态 ======================================
state = struct();
ui.controls = controls;
ui.plotCard = plotCard;
ui.ax = ax;
ui.insetAx = insetAx;
ui.detailSummary = detailSummary;
ui.kpi = kpi;
ui.tabGroup = tabGroup;
ui.tabs = [tabLayout tabTarget tabOptimize tabTrack tabPath tabModel];

syncTargetControls();
updateWeightFormula();
refreshAll();
drawTrackingAxes();

if nargout > 0
    app = struct();
    app.figure = fig;
    app.ui = ui;
    app.controls = controls;
    app.axes = struct('main',ax,'inset',insetAx,'tracking',ui.trackAx);
    app.getState = @getState;
    app.refresh = @refreshAll;
    app.setPose = @apiSetPose;
    app.setTarget = @apiSetTarget;
    app.optimize = @apiOptimize;
    app.saveRecommended = @apiSaveRecommended;
    app.export = @apiExport;
    app.reset = @resetLayout;
    app.loadSaved = @loadSavedRecommendation;
    app.setWeights = @apiSetWeights;
    app.applyPreset = @applyPreset;
    app.toggleCruise = @toggleCruise;
    app.runTracking = @runTrackingSimulation;
    app.toggleTrackingPlayback = @toggleTrackingPlayback;
    app.stopTracking = @stopTrackingPlaybackInternal;
    app.exportTracking = @exportTrackingLog;
    app.getTrackingResult = @getTrackingResult;
    app.getTrackingState = @getTrackingState;
    app.getSerialState = @getSerialState;
    app.detectSerialPorts = @refreshSerialPorts;
    app.getSerialDetection = @getSerialDetection;
    app.getPathConfig = @getPathConfig;
    app.applyPathConfig = @applyPathControlsToCfg;
    app.resetPathConfig = @resetPathControls;
    app.close = @apiClose;
end

%% =======================================================================
%                          界面构建辅助（嵌套函数）
% ========================================================================
    function panel = buildPoseGroup(parent,titleText,accent,rIndex)
        panel = uipanel(parent,'BackgroundColor',colors.white,'BorderType','line', ...
            'HighlightColor',colors.border,'BorderWidth',1);
        panel.Layout.Row = 1 + rIndex;
        ng = uigridlayout(panel,[7 3]);
        ng.RowHeight = {24,22,27,22,27,22,27};
        ng.ColumnWidth = {'1x',82,26};
        ng.Padding = [12 8 12 10];
        ng.RowSpacing = 2;
        ng.ColumnSpacing = 6;
        ng.BackgroundColor = colors.white;
        hdr = uilabel(ng,'Text',titleText,'FontWeight','bold','FontSize',12,'FontColor',accent);
        hdr.Layout.Row = 1; hdr.Layout.Column = [1 3]; hdr.BackgroundColor = colors.white;
        prefix = sprintf('r%d',rIndex);
        keysHere = {[prefix 'x'],[prefix 'y'],[prefix 'yaw']};
        labelsHere = {'X 坐标','Y 坐标','安装偏航角'};
        unitsHere = {'mm','mm','°'};
        limitsHere = {P.boardX_mm,P.boardY_mm,P.yawRange_deg};
        if rIndex == 1, pose = P.radar1; else, pose = P.radar2; end
        valuesHere = [pose.x pose.y pose.yaw];
        for j = 1:3
            key = keysHere{j};
            lab = uilabel(ng,'Text',labelsHere{j},'FontSize',10,'FontColor',colors.muted);
            lab.Layout.Row = 2*j; lab.Layout.Column = 1; lab.BackgroundColor = colors.white;
            sl = uislider(ng,'Limits',limitsHere{j},'Value',valuesHere(j), ...
                'MajorTicks',[],'MinorTicks',[],'FontSize',8, ...
                'ValueChangingFcn',@(s,e) poseSliderChanged(key), ...
                'ValueChangedFcn',@(s,e) poseSliderChanged(key));
            sl.Layout.Row = 2*j+1; sl.Layout.Column = [1 3];
            fld = uieditfield(ng,'numeric','Limits',limitsHere{j},'Value',valuesHere(j), ...
                'ValueDisplayFormat','%.1f','HorizontalAlignment','right', ...
                'ValueChangedFcn',@(s,e) poseFieldChanged(key));
            fld.Layout.Row = 2*j; fld.Layout.Column = 2;
            unitLabel = uilabel(ng,'Text',unitsHere{j},'FontSize',9,'FontColor',colors.muted,'HorizontalAlignment','center');
            unitLabel.Layout.Row = 2*j; unitLabel.Layout.Column = 3; unitLabel.BackgroundColor = colors.white;
            controls.(key) = struct('slider',sl,'field',fld,'limits',limitsHere{j});
        end
    end

    function card = buildKpiCard(parent,titleText,accent,valueStr,detailStr)
        card = struct();
        card.panel = uipanel(parent,'BackgroundColor',colors.white,'BorderType','line', ...
            'HighlightColor',colors.border,'BorderWidth',1);
        kg = uigridlayout(card.panel,[2 3]);
        kg.RowHeight = {18,37};
        kg.ColumnWidth = {5,'1x',104};
        kg.Padding = [10 7 10 8];
        kg.ColumnSpacing = 8;
        kg.RowSpacing = 2;
        kg.BackgroundColor = colors.white;
        card.accent = uipanel(kg,'BackgroundColor',accent,'BorderType','none');
        card.accent.Layout.Row = [1 2]; card.accent.Layout.Column = 1;
        tl = uilabel(kg,'Text',titleText,'FontSize',10,'FontColor',colors.muted);
        tl.Layout.Row = 1; tl.Layout.Column = 2; tl.BackgroundColor = colors.white;
        card.valueLabel = uilabel(kg,'Text',valueStr,'FontSize',23,'FontWeight','bold','FontColor',colors.ink);
        card.valueLabel.Layout.Row = 2; card.valueLabel.Layout.Column = 2; card.valueLabel.BackgroundColor = colors.white;
        card.detailLabel = uilabel(kg,'Text',detailStr,'FontSize',9.5,'FontColor',colors.muted,'HorizontalAlignment','right');
        card.detailLabel.Layout.Row = 1; card.detailLabel.Layout.Column = 3; card.detailLabel.BackgroundColor = colors.white;
        card.detailBottom = uilabel(kg,'Text','','FontSize',9.5,'FontColor',colors.muted,'HorizontalAlignment','right');
        card.detailBottom.Layout.Row = 2; card.detailBottom.Layout.Column = 3; card.detailBottom.BackgroundColor = colors.white;
    end

    function card = buildTargetCard(parent,index,accent,nameText)
        card = struct();
        card.panel = uipanel(parent,'BackgroundColor',colors.white,'BorderType','line', ...
            'HighlightColor',colors.border,'BorderWidth',1);
        card.panel.Layout.Row = 2; card.panel.Layout.Column = index;
        cg = uigridlayout(card.panel,[6 1]);
        cg.RowHeight = {23,17,17,17,17,17};
        cg.ColumnWidth = {'1x'};
        cg.Padding = [8 6 8 6];
        cg.RowSpacing = 1;
        cg.BackgroundColor = colors.white;
        card.header = uilabel(cg,'Text',[nameText '  ·  未探测'],'FontSize',10,'FontWeight','bold','FontColor',accent);
        card.header.Layout.Row = 1; card.header.BackgroundColor = colors.white;
        card.lines = gobjects(1,5);
        for j = 1:5
            card.lines(j) = uilabel(cg,'Text','—','FontSize',9,'FontColor',colors.ink);
            card.lines(j).Layout.Row = j+1; card.lines(j).BackgroundColor = colors.white;
        end
    end

    function applyKpiCard(card,valueStr,detailTop,detailBottom,accent,valueColor)
        card.valueLabel.Text = valueStr;
        card.detailLabel.Text = detailTop;
        card.detailBottom.Text = detailBottom;
        card.accent.BackgroundColor = accent;
        if nargin >= 6, card.valueLabel.FontColor = valueColor; end
    end

    function syncTargetControls()
        ui.target.sliderX.Value = targetXY(1);
        ui.target.fieldX.Value = targetXY(1);
        ui.target.sliderY.Value = targetXY(2);
        ui.target.fieldY.Value = targetXY(2);
    end

    function syncPoseControlsFromP()
        for ii = 1:2
            if ii == 1, pose = P.radar1; else, pose = P.radar2; end
            pref = sprintf('r%d',ii);
            controls.([pref 'x']).slider.Value = pose.x; controls.([pref 'x']).field.Value = pose.x;
            controls.([pref 'y']).slider.Value = pose.y; controls.([pref 'y']).field.Value = pose.y;
            controls.([pref 'yaw']).slider.Value = pose.yaw; controls.([pref 'yaw']).field.Value = pose.yaw;
        end
    end

    function poses = readPosesFromControls()
        poses = struct();
        poses.radar1 = struct('x',controls.r1x.slider.Value,'y',controls.r1y.slider.Value,'yaw',controls.r1yaw.slider.Value);
        poses.radar2 = struct('x',controls.r2x.slider.Value,'y',controls.r2y.slider.Value,'yaw',controls.r2yaw.slider.Value);
    end

% ======================== 事件回调 ======================================
    function poseSliderChanged(key)
        if ~isvalid(fig), return; end
        controls.(key).field.Value = controls.(key).slider.Value;
        P.radar1 = struct('x',controls.r1x.slider.Value,'y',controls.r1y.slider.Value,'yaw',controls.r1yaw.slider.Value);
        P.radar2 = struct('x',controls.r2x.slider.Value,'y',controls.r2y.slider.Value,'yaw',controls.r2yaw.slider.Value);
        clearTrackingSimulation();
        refreshAll();
    end

    function poseFieldChanged(key)
        if ~isvalid(fig), return; end
        controls.(key).slider.Value = controls.(key).field.Value;
        poseSliderChanged(key);
    end

    function targetSliderChanged()
        if ~isvalid(fig), return; end
        targetXY = [ui.target.sliderX.Value; ui.target.sliderY.Value];
        targetXY(1) = min(max(targetXY(1),P.roiX_mm(1)),P.roiX_mm(2));
        targetXY(2) = min(max(targetXY(2),P.roiY_mm(1)),P.roiY_mm(2));
        P.target_mm = targetXY;
        syncTargetControls();
        refreshAll();
    end

    function targetFieldChanged()
        if ~isvalid(fig), return; end
        targetXY = [ui.target.fieldX.Value; ui.target.fieldY.Value];
        targetXY(1) = min(max(targetXY(1),P.roiX_mm(1)),P.roiX_mm(2));
        targetXY(2) = min(max(targetXY(2),P.roiY_mm(1)),P.roiY_mm(2));
        P.target_mm = targetXY;
        syncTargetControls();
        refreshAll();
    end

    function setTargetInternal(xy,stopCruise)
        if nargin < 2, stopCruise = false; end
        if stopCruise && cruiseOn, stopCruiseAnimation(); end
        targetXY = xy(:);
        targetXY(1) = min(max(targetXY(1),P.roiX_mm(1)),P.roiX_mm(2));
        targetXY(2) = min(max(targetXY(2),P.roiY_mm(1)),P.roiY_mm(2));
        P.target_mm = targetXY;
        syncTargetControls();
        refreshAll();
    end

    function applyPreset(kind)
        if cruiseOn, stopCruiseAnimation(); end
        cat = 0;
        switch kind
            case 'overlap', cat = 3;
            case 'blind', cat = 4;
            case 'r1only', cat = 1;
            case 'r2only', cat = 2;
        end
        if ~isfield(state,'grid') || isempty(state.grid), return; end
        g = state.grid;
        idx = find(g.category == cat);
        if isempty(idx)
            ui.footerStatus.Text = sprintf('当前布局不存在该分类，无法放置代表点：%s',kind);
            return;
        end
        % 选择距离该分类像素质心最近的栅格中心，结果确定且位于 ROI 内。
        cx = mean(g.X(idx)); cy = mean(g.Y(idx));
        dd = (g.X(idx)-cx).^2 + (g.Y(idx)-cy).^2;
        [~,j] = min(dd);
        setTargetInternal([g.X(idx(j)); g.Y(idx(j))]);
    end

    function toggleCruise()
        if cruiseOn
            stopCruiseAnimation();
            return;
        end
        if isempty(cruiseTimer) || ~isvalid(cruiseTimer)
            cruiseTimer = timer('ExecutionMode','fixedSpacing','Period',0.12, ...
                'BusyMode','drop','TimerFcn',@(s,e) onCruiseTick(), ...
                'ErrorFcn',@(s,e) onCruiseError());
        end
        cruiseT = 0;
        cruiseOn = true;
        ui.target.cruiseButton.Text = '暂停巡航';
        ui.target.cruiseButton.BackgroundColor = [0.99 0.93 0.90];
        ui.target.cruiseButton.FontColor = colors.dangerDark;
        start(cruiseTimer);
        ui.footerStatus.Text = '目标巡航中：按当前 ROI 的 Lissajous 预设轨迹移动';
    end

    function stopCruiseAnimation()
        wasCruising = cruiseOn;
        cruiseOn = false;
        if ~isempty(cruiseTimer) && isvalid(cruiseTimer)
            try, stop(cruiseTimer); catch, end
        end
        if isvalid(fig)
            ui.target.cruiseButton.Text = '开始巡航';
            ui.target.cruiseButton.BackgroundColor = [0.91 0.95 0.99];
            ui.target.cruiseButton.FontColor = colors.r1Dark;
        end
        if wasCruising && isvalid(fig)
            ui.footerStatus.Text = '目标巡航已停止，可继续手动调整';
        end
    end

    function onCruiseTick()
        if ~cruiseOn || ~isvalid(fig), return; end
        cruiseT = cruiseT + 0.035;
        cx = mean(P.roiX_mm); cy = mean(P.roiY_mm);
        hx = diff(P.roiX_mm)/2; hy = diff(P.roiY_mm)/2;
        tx = cx + 0.68*hx*sin(cruiseT);
        ty = cy + 0.58*hy*sin(1.4*cruiseT + 0.4);
        targetXY = [min(max(tx,P.roiX_mm(1)),P.roiX_mm(2)); ...
                    min(max(ty,P.roiY_mm(1)),P.roiY_mm(2))];
        P.target_mm = targetXY;
        syncTargetControls();
        refreshAll();
    end

    function onCruiseError()
        cruiseOn = false;
        if isvalid(fig), ui.footerStatus.Text = '巡航计时器出现错误，已停止。'; end
    end

    function weightsChanged()
        if ~isvalid(fig), return; end
        vals = [ui.weights(1).Value ui.weights(2).Value ui.weights(3).Value];
        if any(~isfinite(vals)) || any(vals < 0) || sum(vals) <= 0
            uialert(fig,'权重必须非负且不能全为 0。','评分权重','Icon','warning');
            vals = [P.weights.coverage P.weights.blind P.weights.usefulOverlap];
            for jj = 1:3, ui.weights(jj).Value = vals(jj); end
        end
        P.weights = struct('coverage',vals(1),'blind',vals(2),'usefulOverlap',vals(3));
        updateWeightFormula();
        refreshAll();
    end

    function updateWeightFormula()
        w = P.weights;
        ui.formulaLabel.Text = sprintf('Score = %.2f·覆盖 − %.2f·盲区 + %.2f·有效重叠', ...
            w.coverage,w.blind,w.usefulOverlap);
    end

    function resetLayout()
        stopCruiseAnimation();
        P = radar.defaultParams();
        resetTargetToDefault();
        clearTrackingSimulation();
        syncPoseControlsFromP();
        syncWeightsControls();
        updateWeightFormula();
        lastResult = [];
        ui.optSummary.Text = sprintf(['已恢复任务书初始布局并清空上次优化结果。\n\n' ...
            '初始布局：R1(-150,0,-45°)；R2(150,0,45°)。这是仿真的比较基线，不是最终机械参数。']);
        ui.optNotice.Text = '已恢复初始布局；可重新调整滑块或运行自动优化。';
        ui.optNotice.FontColor = colors.muted;
        ui.footerStatus.Text = '已恢复任务书初始布局';
        refreshAll();
    end

    function resetTargetToDefault()
        Pdef = radar.defaultParams();
        targetXY = Pdef.target_mm(:);
        P.target_mm = targetXY;
        syncTargetControls();
    end

    function syncWeightsControls()
        ui.weights(1).Value = P.weights.coverage;
        ui.weights(2).Value = P.weights.blind;
        ui.weights(3).Value = P.weights.usefulOverlap;
    end

    function loadSavedRecommendation()
        stopCruiseAnimation();
        savedFile = fullfile(rootDir,'recommended_layout.m');
        if ~exist(savedFile,'file')
            uialert(fig,'尚未保存推荐布局。请先运行“自动优化并应用”，再点击“保存推荐参数”。', ...
                '载入推荐布局','Icon','info');
            return;
        end
        try
            L = recommended_layout();
            p1 = struct('x',L.radar1.x,'y',L.radar1.y,'yaw',L.radar1.yaw);
            p2 = struct('x',L.radar2.x,'y',L.radar2.y,'yaw',L.radar2.yaw);
            setPoseInternal(p1,p2);
            lastResult = [];
        catch ME
            uialert(fig,['无法读取已保存推荐布局：' ME.message],'载入推荐布局','Icon','error');
            return;
        end
        txt = L;
        msg = sprintf(['已载入已保存的推荐布局（只读快照，不是本次优化结果）。\n\n' ...
            'R1 中心 (%.3f, %.3f) mm，yaw=%.3f°\nR2 中心 (%.3f, %.3f) mm，yaw=%.3f°\n' ...
            '精确间隙 %.4f mm；覆盖率 %.2f%%；盲区率 %.2f%%；重叠/覆盖 %.2f%%\n' ...
            '覆盖 %.4f m²；重叠 %.4f m²；盲区 %.4f m²；保存评分 %.6f\n\n' ...
            '如需在此布局基础上重新优化/保存，请点击“自动优化并应用”。'], ...
            p1.x,p1.y,p1.yaw,p2.x,p2.y,p2.yaw,txt.gap_mm, ...
            100*txt.coverageRatio,100*txt.blindRatio,100*txt.overlapOverCoverage, ...
            txt.coveredArea_m2,txt.overlapArea_m2,txt.blindArea_m2,txt.score);
        ui.optSummary.Text = msg;
        ui.optNotice.Text = sprintf('已载入 recommended_layout.m；源 JSON/报告见 recommended_layout.json / recommended_layout_report.md。');
        ui.optNotice.FontColor = colors.goodDark;
        ui.footerStatus.Text = '已载入已保存的推荐布局';
    end

    function r = optimizeAndApply()
        stopCruiseAnimation();
        vals = [ui.weights(1).Value ui.weights(2).Value ui.weights(3).Value];
        if sum(vals) <= 0
            uialert(fig,'权重不能全为 0。','自动优化','Icon','warning');
            r = [];
            return;
        end
        P.weights = struct('coverage',vals(1),'blind',vals(2),'usefulOverlap',vals(3));
        ui.optNotice.Text = '正在搜索合法布局，请稍候……';
        ui.optNotice.FontColor = colors.r1Dark;
        ui.footerStatus.Text = '自动优化进行中……';
        fig.Pointer = 'watch';
        cleanupPointer = onCleanup(@() restorePointer()); %#ok<NASGU>
        dlg = [];
        if opts.ShowProgress && strcmpi(fig.Visible,'on') && isvalid(fig)
            dlg = uiprogressdlg(fig,'Title','自动优化布局', ...
                'Message','阶段 1/3 · 准备搜索……','Value',0,'Cancelable','off');
        end
        cleanupDlg = onCleanup(@() closeProgress(dlg)); %#ok<NASGU>
        try
            r = radar.optimizeLayout(P, struct('progress',@(f,msg) progressUpdate(dlg,f,msg)));
        catch ME
            ui.optNotice.Text = ['自动优化失败：' ME.message];
            ui.optNotice.FontColor = colors.dangerDark;
            ui.footerStatus.Text = '优化失败';
            uialert(fig,ME.message,'自动优化失败','Icon','error');
            r = [];
            return;
        end
        lastResult = r;
        setPoseInternal(r.bestPose1,r.bestPose2);
        ui.optSummary.Text = renderOptimizationSummary(r);
        ui.optNotice.Text = sprintf('已应用最优合法布局并复算 · %.2f s；点“保存推荐参数”可写入根目录。',r.elapsed_s);
        ui.optNotice.FontColor = colors.goodDark;
        ui.footerStatus.Text = sprintf('自动优化完成：评分 %.4f → %.4f，已应用推荐布局',r.initialScore,r.bestScore);
    end

    function restorePointer()
        try
            if isvalid(fig), fig.Pointer = 'arrow'; end
        catch
        end
    end

    function progressUpdate(dlg,f,msg)
        if ~isempty(dlg) && isvalid(dlg)
            dlg.Value = min(max(f,0),1);
            dlg.Message = msg;
            drawnow limitrate;
        elseif isvalid(fig)
            ui.footerStatus.Text = msg;
            drawnow limitrate;
        end
    end

    function closeProgress(dlg)
        try
            if ~isempty(dlg) && isvalid(dlg), close(dlg); end
        catch
        end
    end

    function txt = renderOptimizationSummary(r)
        s = r.bestStats; rep = r.bestReport;
        txt = strjoin({ ...
            sprintf('已找到并应用更优的合法布局  ·  搜索用时 %.2f s',r.elapsed_s), ...
            '', ...
            sprintf('雷达 1：封装中心 x=%.3f mm, y=%.3f mm, yaw=%.3f°', ...
                r.bestPose1.x,r.bestPose1.y,r.bestPose1.yaw), ...
            sprintf('雷达 2：封装中心 x=%.3f mm, y=%.3f mm, yaw=%.3f°', ...
                r.bestPose2.x,r.bestPose2.y,r.bestPose2.yaw), ...
            sprintf('精确间隙 %.4f mm（≥ %.1f mm）；底板余量 %.2f/%.2f mm（自动优化偏好≥5 mm）。', ...
                rep.gap_mm,P.minGap_mm,rep.boardMargin_mm(1),rep.boardMargin_mm(2)), ...
            '', ...
            sprintf('ROI 覆盖率 %.2f%%  ·  盲区率 %.2f%%  ·  重叠/覆盖 %.2f%%', ...
                100*s.coverageRatio,100*s.blindRatio,100*s.overlapOverCoverage), ...
            sprintf('覆盖 %.4f m²  ·  重叠 %.4f m²  ·  盲区 %.4f m²（ROI %.2f m²）', ...
                s.coveredArea_m2,s.overlapArea_m2,s.blindArea_m2,s.roiArea_m2), ...
            sprintf('优先走廊覆盖率 %.2f%%  ·  有效重叠率 %.2f%%（走廊面积 %.3f m²）', ...
                100*s.priorityCoverageRatio,100*s.usefulOverlapRatio,s.priorityArea_m2), ...
            '', ...
            sprintf('评分 %.6f（初始 %.6f，提升 +%.6f）',r.bestScore,r.initialScore,r.scoreImprovement), ...
            sprintf('权重：覆盖 %.3f / 盲区 %.3f / 有效重叠 %.3f', ...
                r.weights.coverage,r.weights.blind,r.weights.usefulOverlap), ...
            sprintf('搜索：%d 个外展/内聚对称粗搜候选，%d 个可行；%d 个精修种子；累计评估 %d 次。', ...
                r.coarseCandidates,r.feasibleCoarse,r.seedCount,r.evaluations), ...
            sprintf('栅格：粗搜 %.0f mm → 精修 %.0f mm → 终评 %.0f mm；方法：%s。', ...
                r.gridStepCoarse_mm,r.gridStepRefine_mm,r.gridStepFine_mm,r.method), ...
            '', ...
            '提示：改变权重会改变取舍；评分更高不等于真实环境必然更好，仍需实测。'}, newline);
    end

    function saveLastRecommendation()
        if isempty(lastResult)
            uialert(fig,'当前没有本会话的优化结果。请先点击“自动优化并应用”，或先载入保存的推荐再重新优化。', ...
                '保存推荐参数','Icon','info');
            return;
        end
        try
            files = radar.saveRecommendation(lastResult,P,rootDir);
            ui.optNotice.Text = sprintf('已保存：%s；%s；%s', ...
                'recommended_layout.json','recommended_layout.m','recommended_layout_report.md');
            ui.optNotice.FontColor = colors.goodDark;
            ui.footerStatus.Text = ['推荐参数已保存 → ' files.json];
        catch ME
            uialert(fig,ME.message,'保存推荐参数失败','Icon','error');
        end
    end

    function exportSnapshot()
        stopCruiseAnimation();
        try
            files = radar.exportCurrentResult(P,P.radar1,P.radar2,fullfile(rootDir,'output'));
            ui.footerStatus.Text = ['当前结果已导出 → output\current_result.json / current_result_report.md'];
            ui.optNotice.Text = sprintf('当前快照已导出：%s；%s',files.json,files.markdown);
            ui.optNotice.FontColor = colors.goodDark;
        catch ME
            uialert(fig,ME.message,'导出结果失败','Icon','error');
        end
    end

    function setPoseInternal(p1,p2)
        P.radar1 = struct('x',p1.x,'y',p1.y,'yaw',p1.yaw);
        P.radar2 = struct('x',p2.x,'y',p2.y,'yaw',p2.yaw);
        clearTrackingSimulation();
        syncPoseControlsFromP();
        refreshAll();
    end

    function s = getState()
        s = state;
    end

    function apiSetPose(p1,p2)
        stopCruiseAnimation();
        setPoseInternal(p1,p2);
    end

    function apiSetTarget(xy)
        setTargetInternal(xy,true);
    end

    function r = apiOptimize()
        r = optimizeAndApply();
    end

    function files = apiSaveRecommended()
        if isempty(lastResult)
            error('radar:NoOptimizationResult','没有可保存的优化结果，请先运行 optimize。');
        end
        files = radar.saveRecommendation(lastResult,P,rootDir);
    end

    function files = apiExport()
        files = radar.exportCurrentResult(P,P.radar1,P.radar2,fullfile(rootDir,'output'));
    end

    function apiSetWeights(w)
        ui.weights(1).Value = w(1);
        ui.weights(2).Value = w(2);
        ui.weights(3).Value = w(3);
        weightsChanged();
    end

% ======================== v4 随机轨迹参数面板 ============================
    function setPathControlsFromCfg()
        if ~isfield(ui,'pathControls'), return; end
        pc = ui.pathControls;
        ex = trackCfg.pathEnvelopeX_mm; ey = trackCfg.pathEnvelopeY_mm;
        cx = mean(ex); cy = mean(ey); hw = diff(ex)/2; hh = diff(ey)/2;
        pc.cx.slider.Value = cx; pc.cx.field.Value = cx;
        pc.cy.slider.Value = cy; pc.cy.field.Value = cy;
        maxHW = min(cx-P.roiX_mm(1),P.roiX_mm(2)-cx);
        maxHH = min(cy-P.roiY_mm(1),P.roiY_mm(2)-cy);
        pc.halfW.slider.Limits = [min(200,maxHW), maxHW];
        pc.halfH.slider.Limits = [min(200,maxHH), maxHH];
        hw = min(max(hw,200),maxHW); hh = min(max(hh,200),maxHH);
        pc.halfW.slider.Value = hw; pc.halfW.field.Value = hw;
        pc.halfH.slider.Value = hh; pc.halfH.field.Value = hh;
        pc.speed.slider.Value = trackCfg.pathSpeedScale;
        pc.speed.field.Value = trackCfg.pathSpeedScale;
        if isempty(trackCfg.pathSeed), seedValue = 0; else, seedValue = trackCfg.pathSeed; end
        pc.seed.field.Value = seedValue;
    end

    function normalizePathControls()
        pc = ui.pathControls;
        % 中心为canonical；以域值为准，限制在中心允许区间。
        cx = min(max(pc.cx.field.Value,cxLim(1)),cxLim(2));
        cy = min(max(pc.cy.field.Value,cyLim(1)),cyLim(2));
        pc.cx.field.Value = cx; pc.cx.slider.Value = cx;
        pc.cy.field.Value = cy; pc.cy.slider.Value = cy;
        maxHW = min(cx-P.roiX_mm(1),P.roiX_mm(2)-cx);
        maxHH = min(cy-P.roiY_mm(1),P.roiY_mm(2)-cy);
        pc.halfW.slider.Limits = [min(200,maxHW), maxHW];
        pc.halfH.slider.Limits = [min(200,maxHH), maxHH];
        hw = min(max(pc.halfW.field.Value,200),maxHW);
        hh = min(max(pc.halfH.field.Value,200),maxHH);
        pc.halfW.field.Value = hw; pc.halfW.slider.Value = hw;
        pc.halfH.field.Value = hh; pc.halfH.slider.Value = hh;
        sp = min(max(pc.speed.field.Value,0.2),2.0);
        pc.speed.field.Value = sp; pc.speed.slider.Value = sp;
        sd = round(min(max(pc.seed.field.Value,0),2147483646));
        pc.seed.field.Value = sd;
    end

    function pathSliderChanged(key)
        if ~isvalid(fig), return; end
        spec = ui.pathControls.(key);
        spec.field.Value = spec.slider.Value;
        normalizePathControls();
        applyPathControlsToCfg();
    end

    function pathFieldChanged(key)
        if ~isvalid(fig), return; end
        spec = ui.pathControls.(key);
        if spec.hasSlider
            spec.slider.Value = spec.field.Value;
        end
        normalizePathControls();
        applyPathControlsToCfg();
    end

    function ok = applyPathControlsToCfg()
        ok = false;
        if ~isfield(ui,'pathControls'), return; end
        normalizePathControls();
        pc = ui.pathControls;
        cx = pc.cx.field.Value; cy = pc.cy.field.Value;
        hw = pc.halfW.field.Value; hh = pc.halfH.field.Value;
        sp = pc.speed.field.Value; sd = round(pc.seed.field.Value);
        ex = [cx-hw, cx+hw]; ey = [cy-hh, cy+hh];
        if ex(1) < P.roiX_mm(1)-1e-9 || ex(2) > P.roiX_mm(2)+1e-9 || ...
           ey(1) < P.roiY_mm(1)-1e-9 || ey(2) > P.roiY_mm(2)+1e-9
            ui.footerStatus.Text = '轨迹包络必须完全位于监测ROI内，参数未应用';
            return;
        end
        trackCfg.pathEnvelopeX_mm = ex;
        trackCfg.pathEnvelopeY_mm = ey;
        trackCfg.pathSpeedScale = sp;
        if sd == 0, trackCfg.pathSeed = []; else, trackCfg.pathSeed = sd; end
        updatePathSummary();
        ok = true;
    end

    function updatePathSummary()
        if ~isfield(ui,'pathSummary'), return; end
        ex = trackCfg.pathEnvelopeX_mm; ey = trackCfg.pathEnvelopeY_mm;
        cx = mean(ex); cy = mean(ey); hx = diff(ex)/2; hy = diff(ey)/2;
        jt = trackCfg.pathCenterJitterFraction;
        ampXRange = hx*trackCfg.pathAmpFractionX; ampYRange = hy*trackCfg.pathAmpFractionY;
        wx = trackCfg.pathOmegaXRange*trackCfg.pathSpeedScale;
        wy = trackCfg.pathOmegaYRange*trackCfg.pathSpeedScale;
        if isempty(trackCfg.pathSeed), seedTxt = '自动随机'; else, seedTxt = sprintf('固定%.0f',trackCfg.pathSeed); end
        xmin = cx-(jt+trackCfg.pathAmpFractionX(2))*hx; xmax = cx+(jt+trackCfg.pathAmpFractionX(2))*hx;
        ymin = cy-(jt+trackCfg.pathAmpFractionY(2))*hy; ymax = cy+(jt+trackCfg.pathAmpFractionY(2))*hy;
        ui.pathSummary.Text = sprintf(['包络 X[%.0f,%.0f] · Y[%.0f,%.0f] mm｜宽%.0f×高%.0f｜种子：%s\n' ...
            '幅值 X%.0f..%.0f · Y%.0f..%.0f mm · 抖动±%.0f/±%.0f mm\n' ...
            'ωx %.3f..%.3f · ωy %.3f..%.3f rad/s · 速度×%.2f\n' ...
            '最大范围 X[%.0f,%.0f] · Y[%.0f,%.0f] mm（始终在包络/ROI内）'], ...
            ex(1),ex(2),ey(1),ey(2),diff(ex),diff(ey),seedTxt, ...
            ampXRange(1),ampXRange(2),ampYRange(1),ampYRange(2),jt*hx,jt*hy,wx(1),wx(2),wy(1),wy(2), ...
            trackCfg.pathSpeedScale,xmin,xmax,ymin,ymax);
    end

    function resetPathControls()
        if ~isvalid(fig), return; end
        trackCfg = track.defaultConfig();
        setPathControlsFromCfg();
        applyPathControlsToCfg();
        ui.footerStatus.Text = '已恢复默认随机轨迹参数（放大包络/速度倍率0.70/自动seed），下次运行生效';
    end

    function applyPathAndRun()
        if ~applyPathControlsToCfg(), return; end
        ui.tabGroup.SelectedTab = tabTrack;
        drawnow;
        runTrackingSimulation();
    end

    function cfgOut = getPathConfig()
        cfgOut = trackCfg;
    end

% ======================== 可选物理串口发送 ================================
    function serialSettingsChanged()
        if ~isvalid(fig), return; end
        if ~logical(ui.track.serialEnable.Value)
            closeTrackingSerial(true);
            ui.track.serialStatus.Text = '仅虚拟（默认）';
            ui.track.serialStatus.FontColor = colors.muted;
            ui.footerStatus.Text = '物理串口已关闭，继续仅虚拟闭环';
            return;
        end
        portName = strtrim(char(ui.track.serialPort.Value));
        if ~isempty(portName)
            portName = upper(portName);
            ui.track.serialPort.Value = portName;
        end
        if isempty(portName)
            ui.track.serialEnable.Value = false;
            ui.track.serialStatus.Text = '请填COM口';
            ui.track.serialStatus.FontColor = colors.dangerDark;
            return;
        end
        ui.track.serialStatus.Text = sprintf('%s 待运行',upper(portName));
        ui.track.serialStatus.FontColor = [0.56 0.35 0.02];
    end

    function refreshSerialPorts()
        lastSerialDetection = [];
        try
            det = gimbal.listSerialPorts();
            lastSerialDetection = det;
            if isempty(det.ports)
                ui.track.serialStatus.Text = '未检测到串口';
                ui.track.serialStatus.FontColor = colors.dangerDark;
                ui.track.serialStatus.Tooltip = det.note;
                ui.footerStatus.Text = det.note;
            else
                selected = det.selected;
                selDetail = det.details(1);
                ui.track.serialPort.Value = selected;
                ui.track.serialStatus.Text = sprintf('已选 %s',selected);
                if selDetail.available
                    ui.track.serialStatus.FontColor = colors.r1Dark;
                else
                    ui.track.serialStatus.FontColor = [0.56 0.35 0.02];
                end
                % tooltip/页脚显示排序依据和全部候选，便于人工确认，不再盲目取第一个COM。
                detailLines = cell(numel(det.details),1);
                for ii = 1:numel(det.details)
                    detItem = det.details(ii);
                    detailLines{ii} = sprintf('%s  score=%.1f  %s  %s', ...
                        detItem.port,detItem.score,detItem.classification,detItem.reason);
                    if ~strcmp(detItem.friendlyName,'(未提供PnP名称)')
                        detailLines{ii} = [detailLines{ii} '  ' detItem.friendlyName];
                    end
                end
                ui.track.serialStatus.Tooltip = strjoin(detailLines,newline);
                ui.footerStatus.Text = sprintf('串口检测：候选 %s → 已选用 %s（%s）', ...
                    strjoin(det.ports,'/'),selected,det.details(1).reason);
                if ~selDetail.available
                    ui.track.serialStatus.Text = sprintf('%s 当前不可用',selected);
                    ui.footerStatus.Text = [ui.footerStatus.Text '；运行前请检查连接/占用'];
                end
            end
        catch ME
            ui.track.serialStatus.Text = '串口检测失败';
            ui.track.serialStatus.FontColor = colors.dangerDark;
            ui.track.serialStatus.Tooltip = ME.message;
            ui.footerStatus.Text = ['检测串口失败：' ME.message];
        end
    end

    function closeTrackingSerial(sendStop)
        if nargin < 1 || isempty(sendStop), sendStop = true; end
        if isempty(trackSerial), return; end
        portName = char(trackSerial.PortName);
        try
            if sendStop && trackSerial.IsOpen && ~isempty(trackResult) && ...
                    isfield(trackResult,'stopFrame')
                trackSerial.send(trackResult.stopFrame,NaN);
            end
        catch
        end
        try, trackSerial.close(); catch, end
        trackSerial = [];
        try
            if isvalid(fig) && isfield(ui,'track') && isfield(ui.track,'serialStatus')
                if logical(ui.track.serialEnable.Value)
                    ui.track.serialStatus.Text = sprintf('%s 已关闭',upper(portName));
                    ui.track.serialStatus.FontColor = [0.56 0.35 0.02];
                else
                    ui.track.serialStatus.Text = '仅虚拟（默认）';
                    ui.track.serialStatus.FontColor = colors.muted;
                end
            end
        catch
        end
    end

    function openTrackingSerialIfRequested()
        if ~isvalid(fig) || ~isfield(ui,'track') || ~isfield(ui.track,'serialEnable')
            return;
        end
        if ~logical(ui.track.serialEnable.Value)
            ui.track.serialStatus.Text = '仅虚拟（默认）';
            ui.track.serialStatus.FontColor = colors.muted;
            return;
        end
        portName = strtrim(char(ui.track.serialPort.Value));
        if isempty(portName)
            ui.track.serialEnable.Value = false;
            ui.track.serialStatus.Text = 'COM口为空';
            ui.track.serialStatus.FontColor = colors.dangerDark;
            return;
        end
        try
            handshakeOpts = struct('releaseDTR',logical(ui.track.dtrCheck.Value), ...
                'releaseRTS',logical(ui.track.rtsCheck.Value), ...
                'bootDelay_s',double(ui.track.bootDelay.Value));
            transport = gimbal.SerialTransport(portName,115200,false,handshakeOpts);
            seqText = strjoin(transport.getOpenSequence(),' → ');
            ui.track.serialStatus.Text = sprintf('%s 握手…',upper(portName));
            ui.track.serialStatus.FontColor = [0.56 0.35 0.02];
            ui.footerStatus.Text = sprintf('正在打开 %s：%s；首帧前需等固件启动/flush…', ...
                upper(portName),seqText);
            drawnow;
            transport.open();
            trackSerial = transport;
            ui.track.serialStatus.Text = sprintf('%s 已打开',upper(portName));
            if isempty(transport.HandshakeWarning)
                ui.track.serialStatus.FontColor = colors.goodDark;
                ui.footerStatus.Text = sprintf(['物理串口 %s 已安全打开：%s，flush后首帧发送；' ...
                    'DTR已释放=%d，RTS已释放=%d'],upper(portName),seqText, ...
                    transport.DTRReleased,transport.RTSReleased);
            else
                ui.track.serialStatus.FontColor = [0.56 0.35 0.02];
                ui.footerStatus.Text = ['串口已打开但握手线释放有警告（若下位机锁死请停止发送/手动复位）：' ...
                    transport.HandshakeWarning];
            end
            ui.track.serialStatus.Tooltip = sprintf(['%s · 115200 8N1 · 物理串口实时发送已启用\n' ...
                '防锁死顺序：%s\n实际执行：%s\n握手警告：%s'],upper(portName),seqText, ...
                strjoin(transport.OpenTrace,' → '), ...
                ternary(isempty(transport.HandshakeWarning),'无',transport.HandshakeWarning));
        catch ME
            trackSerial = [];
            ui.track.serialEnable.Value = false;
            msg = regexprep(ME.message,'\s+',' ');
            if numel(msg) > 78, msg = [msg(1:75) '...']; end
            ui.track.serialStatus.Text = sprintf('%s 打开失败',upper(portName));
            ui.track.serialStatus.FontColor = colors.dangerDark;
            ui.track.serialStatus.Tooltip = ['串口打开失败，已回退仅虚拟：' msg];
            ui.footerStatus.Text = '物理串口不可用，已自动回退为仅虚拟仿真';
            if strcmpi(fig.Visible,'on')
                uialert(fig,['无法打开物理串口 ' upper(portName) '，已自动回退为仅虚拟仿真。\n' msg], ...
                    '串口不可用','Icon','warning');
            end
        end
    end

    function sendTrackingFrameToSerial(k)
        if isempty(trackSerial) || ~trackSerial.IsOpen || isempty(trackResult) || ...
                k < 1 || k > numel(trackResult.commandValid)
            return;
        end
        if ~trackResult.commandValid(k), return; end
        seq = trackResult.ackSeq(k);
        if ~isfinite(seq), seq = k-1; end
        try
            trackSerial.send(trackResult.commandFrames(k,:),seq);
            ui.track.serialStatus.Text = sprintf('%s 发%d帧', ...
                upper(trackSerial.PortName),trackSerial.FramesSent);
            if isempty(trackSerial.HandshakeWarning)
                ui.track.serialStatus.FontColor = colors.goodDark;
                hsSuffix = '';
            else
                ui.track.serialStatus.FontColor = [0.56 0.35 0.02];
                hsSuffix = [' · 握手警告：' trackSerial.HandshakeWarning];
            end
            ui.track.serialStatus.Tooltip = sprintf('%s · 已发%d帧/%d字节 · seq=%d · t=%.1fs%s', ...
                upper(trackSerial.PortName),trackSerial.FramesSent,trackSerial.BytesSent,seq,trackResult.time_s(k), ...
                hsSuffix);
        catch ME
            portName = char(trackSerial.PortName);
            try, trackSerial.close(); catch, end
            trackSerial = [];
            ui.track.serialEnable.Value = false;
            msg = regexprep(ME.message,'\s+',' ');
            if numel(msg) > 70, msg = [msg(1:67) '...']; end
            ui.track.serialStatus.Text = sprintf('%s 发送失败',upper(portName));
            ui.track.serialStatus.FontColor = colors.dangerDark;
            ui.track.serialStatus.Tooltip = sprintf('%s 发送失败，已回退仅虚拟：%s',upper(portName),msg);
            ui.footerStatus.Text = '物理串口发送失败，已回退仅虚拟回放';
        end
    end

    function sendTrackingStopToSerial()
        if isempty(trackSerial) || ~trackSerial.IsOpen || isempty(trackResult), return; end
        try
            trackSerial.send(trackResult.stopFrame,NaN);
            ui.track.serialStatus.Text = sprintf('%s 已发STOP',upper(trackSerial.PortName));
            ui.track.serialStatus.FontColor = colors.goodDark;
            ui.track.serialStatus.Tooltip = sprintf('%s · STOP已发送 · 共%d帧/%d字节', ...
                upper(trackSerial.PortName),trackSerial.FramesSent,trackSerial.BytesSent);
        catch ME
            portName = char(trackSerial.PortName);
            try, trackSerial.close(); catch, end
            trackSerial = [];
            ui.track.serialEnable.Value = false;
            ui.track.serialStatus.Text = sprintf('%s STOP失败',upper(portName));
            ui.track.serialStatus.FontColor = colors.dangerDark;
            ui.track.serialStatus.Tooltip = sprintf('%s STOP发送失败：%s',upper(portName),ME.message);
        end
    end

% ======================== 跟踪/串口仿真回调 =============================
    function res = runTrackingSimulation()
        res = [];
        if ~isvalid(fig), return; end
        if ~applyPathControlsToCfg()
            ui.footerStatus.Text = '轨迹参数无效：未运行跟踪仿真';
            return;
        end
        stopCruiseAnimation();
        closeTrackingSerial(true);
        stopTrackingPlaybackInternal();
        ui.trackBtnRun.Enable = 'off';
        ui.trackBtnPause.Enable = 'off';
        ui.trackBtnExport.Enable = 'off';
        ui.trackBtnRun.Text = '计算中…';
        ui.trackStatusTitle.Text = '正在生成官方串口帧并运行闭环…';
        ui.trackStatusMessage.Text = '241帧 @10Hz：编码→流式解析→Kalman→270°舵机→CRC/ACK回环';
        ui.footerStatus.Text = '跟踪闭环仿真计算中…';
        drawnow;
        try
            res = track.simulate(P,trackCfg);
        catch ME
            ui.trackBtnRun.Enable = 'on';
            ui.trackBtnRun.Text = '运行跟踪仿真';
            ui.trackStatusTitle.Text = '跟踪仿真失败';
            ui.trackStatusMessage.Text = ME.message;
            ui.footerStatus.Text = '跟踪仿真失败';
            uialert(fig,ME.message,'跟踪仿真失败','Icon','error');
            return;
        end
        trackResult = res;
        trackIndex = 1;
        trackPlaying = false;
        ui.trackBtnRun.Enable = 'on';
        ui.trackBtnRun.Text = '重新运行仿真';
        ui.trackBtnPause.Enable = 'on';
        ui.trackBtnExport.Enable = 'on';
        ui.trackBtnPause.Text = '暂停回放';
        m = res.metrics;
        ui.trackNote.Text = sprintf(['闭环：%d帧 · seed=%.0f · 检测R1 %.1f%%/R2 %.1f%% · 位置RMS %.1f mm · 预测RMS %.1f mm\n' ...
            '虚拟回环：%d条PAN_SET，ACK %d/%d；%s。当前仅Y平面(方位)270°舵机。'], ...
            m.frames,res.pathSeed,100*m.detectionRate1,100*m.detectionRate2, ...
            m.rmsPositionError_mm,m.rmsPredictionError_mm,m.commandFrames,m.ackOkFrames, ...
            ternary(m.stopAckOk,'STOP ACK OK','STOP ACK FAIL'));
        openTrackingSerialIfRequested();
        ui.footerStatus.Text = '跟踪闭环仿真完成，正在回放；可暂停或导出日志';
        refreshAll();   % 以 trackResult 非空重绘底图：隐藏静态目标，保留跟踪overlay
        renderTrackingFrame();
        sendTrackingFrameToSerial(1);
        startTrackTimer();
    end

    function startTrackTimer()
        if isempty(trackResult) || ~isvalid(fig), return; end
        if isempty(trackTimer) || ~isvalid(trackTimer)
            trackTimer = timer('ExecutionMode','fixedSpacing','Period',0.12, ...
                'BusyMode','drop','TimerFcn',@(s,e) onTrackTick(), ...
                'ErrorFcn',@(s,e) onTrackTimerError());
        end
        try
            start(trackTimer);
            trackPlaying = true;
            ui.trackBtnPause.Text = '暂停回放';
        catch ME
            trackPlaying = false;
            ui.footerStatus.Text = ['跟踪回放计时器启动失败：' ME.message];
        end
    end

    function toggleTrackingPlayback()
        if isempty(trackResult) || ~isvalid(fig), return; end
        if trackPlaying
            stopTrackingPlaybackInternal();
            ui.footerStatus.Text = '跟踪回放已暂停，可点击“继续回放”或导出日志';
        else
            if trackIndex < 1 || trackIndex >= numel(trackResult.time_s), trackIndex = 1; end
            startTrackTimer();
            if trackPlaying
                sendTrackingFrameToSerial(trackIndex);
                ui.footerStatus.Text = '跟踪回放继续';
                renderTrackingFrame();
            end
        end
    end

    function stopTrackingPlaybackInternal()
        trackPlaying = false;
        try
            if ~isempty(trackTimer) && isvalid(trackTimer), stop(trackTimer); end
        catch
        end
        if isvalid(fig) && isfield(ui,'trackBtnPause') && isgraphics(ui.trackBtnPause)
            ui.trackBtnPause.Text = '继续回放';
        end
    end

    function onTrackTick()
        if ~trackPlaying || isempty(trackResult) || ~isvalid(fig), return; end
        n = numel(trackResult.time_s);
        if trackIndex < n
            trackIndex = trackIndex + 1;
            sendTrackingFrameToSerial(trackIndex);
        else
            if ~isempty(trackSerial) && trackSerial.IsOpen
                % 物理串口回放结束：发送一级STOP停用帧并停止回放，避免旧seq循环。
                sendTrackingStopToSerial();
                trackPlaying = false;
                try
                    if ~isempty(trackTimer) && isvalid(trackTimer), stop(trackTimer); end
                catch
                end
                ui.trackBtnPause.Text = '重新播放';
                ui.footerStatus.Text = '跟踪回放结束：已通过物理串口发送STOP，舵机安全停用';
                renderTrackingFrame();
                return;
            else
                trackIndex = 1;
            end
        end
        renderTrackingFrame();
    end

    function onTrackTimerError()
        trackPlaying = false;
        if isvalid(fig)
            ui.footerStatus.Text = '跟踪回放计时器出现错误，已停止。';
        end
    end

    function clearTrackingSimulation()
        closeTrackingSerial(true);
        stopTrackingPlaybackInternal();
        deleteTrackingOverlay();
        trackResult = [];
        trackIndex = 0;
        trackPlaying = false;
        if ~isvalid(fig) || ~isfield(ui,'trackAx') || ~isgraphics(ui.trackAx)
            return;
        end
        ui.trackBtnRun.Enable = 'on';
        ui.trackBtnRun.Text = '运行跟踪仿真';
        ui.trackBtnPause.Enable = 'off';
        ui.trackBtnPause.Text = '暂停回放';
        ui.trackBtnExport.Enable = 'off';
        ui.trackStatusTitle.Text = '等待仿真';
        ui.trackStatusTitle.FontColor = colors.r1Dark;
        ui.trackStatusMessage.Text = '当前布局已变化，请重新运行跟踪仿真。';
        ui.trackInfo.Text = '尚未运行。请点击“运行跟踪仿真”。';
        gcfg0 = gimbal.defaultConfig();
        ui.trackNote.Text = sprintf(['算法链：LD2450 官方30字节帧（AA FF 03 00 … 55 CC，10 Hz，符号位编码）→ 流式解析 → ' ...
            '双雷达局部→全局 → CV Kalman + 马氏门限/融合 → 提前 %.2f s预测 → 270°舵机限幅/限速 → A5 5A PAN_SET + CRC16。' ...
            '\n每次运行在可调包络内随机生成路径并记录seed；默认仅虚拟闭环，不访问任何串口。勾选“物理串口发送”才打开所选COM并实时发送同一命令帧。'], ...
            gcfg0.lookahead_s);
        ui.footerStatus.Text = '布局变化，跟踪仿真结果已清空';
        drawTrackingAxes();
    end

    function renderTrackingFrame()
        if isempty(trackResult) || trackIndex < 1 || trackIndex > numel(trackResult.time_s)
            return;
        end
        res = trackResult;
        k = trackIndex;
        t = res.time_s(k);
        drawTrackingAxes();
        drawTrackingOverlayOnMain();
        switch res.trackingStatus{k}
            case 'tracking', statusTxt = 'Kalman 跟踪更新';
            case 'coasting', statusTxt = '预测滑行（当前帧无有效观测）';
            otherwise, statusTxt = '航迹丢失/等待重捕';
        end
        switch res.trackingStatus{k}
            case 'tracking', ui.trackStatusTitle.FontColor = colors.goodDark;
            case 'coasting', ui.trackStatusTitle.FontColor = [0.56 0.35 0.02];
            otherwise, ui.trackStatusTitle.FontColor = colors.dangerDark;
        end
        if res.detected1(k) && res.detected2(k)
            detTxt = '双雷达同时观测';
        elseif res.detected1(k)
            detTxt = '仅雷达1观测';
        elseif res.detected2(k)
            detTxt = '仅雷达2观测';
        else
            detTxt = '无雷达观测（遮挡/盲区）';
        end
        ui.trackStatusTitle.Text = sprintf('t = %.1f s  ·  %s  ·  %s',t,statusTxt,detTxt);
        ui.trackStatusMessage.Text = sprintf('本帧解析到 %d 个雷达目标槽；融合使用 %d 个观测；连续丢失 %d 帧', ...
            res.parsedTargetCount1(k)+res.parsedTargetCount2(k),res.usedMeasurements(k),res.missedFrames(k));

        lines = {};
        if isfinite(res.estimated_mm(k,1))
            errNow = hypot(res.estimated_mm(k,1)-res.truth_mm(k,1), ...
                res.estimated_mm(k,2)-res.truth_mm(k,2));
            lines{end+1} = sprintf('真值 (%.1f, %.1f) · 估计 (%.1f, %.1f) mm · 误差 %.1f mm', ...
                res.truth_mm(k,1),res.truth_mm(k,2),res.estimated_mm(k,1),res.estimated_mm(k,2),errNow);
            lines{end+1} = sprintf('估计速度 Vx %+.1f, Vy %+.1f mm/s · |v| %.1f mm/s · 位置σ %.1f mm', ...
                res.velocity_mm_s(k,1),res.velocity_mm_s(k,2),res.speedEst_mm_s(k),res.positionStd_mm(k));
            lines{end+1} = sprintf('提前 %.2f s 预测 (%.1f, %.1f) mm · 预测方位 %+.2f°', ...
                res.config.gimbal.lookahead_s,res.predicted_mm(k,1),res.predicted_mm(k,2),res.bearing_deg(k));
            if res.commandValid(k)
                lines{end+1} = sprintf('舵机行程 %.2f° / 270° · PWM %d µs · 限幅:%s · 限速:%s', ...
                    res.servoTravel_deg(k),res.pwm_us(k),ternary(res.saturated(k),'是','否'), ...
                    ternary(res.rateLimited(k),'是','否'));
                lines{end+1} = sprintf('PAN_SET  %s',gimbal.hexString(res.commandFrames(k,:)));
                lines{end+1} = sprintf('ACK  %s  →  %s',gimbal.hexString(res.ackFrames(k,:)), ...
                    ternary(res.ackOk(k),'CRC/回显校验通过','ACK失败'));
            else
                lines{end+1} = '本帧无有效目标，保持上一舵机行程且不下发新PWM。';
            end
        else
            lines{end+1} = '航迹尚未建立：等待任一雷达给出落入扇区/距离范围的目标槽。';
            lines{end+1} = '搜索阶段不下发云台舵机命令，舵机保持中位/上次有效位置。';
        end
        ui.trackInfo.Text = strjoin(lines,newline);
    end

    function drawTrackingAxes()
        axT = ui.trackAx;
        cla(axT);
        hold(axT,'on');
        axT.Color = [0.982 0.987 0.995];
        axT.XColor = colors.muted; axT.YColor = colors.muted;
        axT.FontSize = 9; axT.Box = 'on'; axT.Layer = 'top';
        grid(axT,'on'); axT.GridAlpha = 0.12;
        xlabel(axT,'全局 X / mm','FontSize',9,'Color',colors.muted);
        ylabel(axT,'全局 Y / mm','FontSize',9,'Color',colors.muted);
        if isempty(trackResult)
            axT.XLim = P.roiX_mm; axT.YLim = P.roiY_mm;
            axT.DataAspectRatio = [1 1 1];
            title(axT,'目标轨迹 · 等待运行仿真','FontSize',10,'Color',colors.ink,'FontWeight','bold');
            text(axT,mean(P.roiX_mm),mean(P.roiY_mm),'点击“运行跟踪仿真”生成闭环回放', ...
                'HorizontalAlignment','center','FontSize',9,'Color',colors.muted, ...
                'BackgroundColor',[1 1 1],'Margin',3);
            return;
        end
        res = trackResult;
        k = trackIndex;
        pcfg = res.config.path;
        cx = pcfg.center_mm(1); cy = pcfg.center_mm(2);
        axT.XLim = [cx-pcfg.ampX_mm-320, cx+pcfg.ampX_mm+320];
        axT.YLim = [cy-pcfg.ampY_mm-320, cy+pcfg.ampY_mm+320];
        axT.DataAspectRatio = [1 1 1];
        plot(axT,res.truth_mm(:,1),res.truth_mm(:,2),'-','Color',[0.64 0.68 0.74],'LineWidth',1.4);
        validEst = isfinite(res.estimated_mm(:,1));
        if any(validEst)
            plot(axT,res.estimated_mm(validEst,1),res.estimated_mm(validEst,2),'-', ...
                'Color',colors.r1,'LineWidth',1.5);
            idxEst = find(validEst & (1:numel(validEst)).' <= k);
            if ~isempty(idxEst)
                plot(axT,res.estimated_mm(idxEst,1),res.estimated_mm(idxEst,2),'-', ...
                    'Color',colors.r1,'LineWidth',2);
            end
        end
        validPred = isfinite(res.predicted_mm(:,1));
        if any(validPred)
            plot(axT,res.predicted_mm(validPred,1),res.predicted_mm(validPred,2),'--', ...
                'Color',colors.r2,'LineWidth',1.1);
        end
        plot(axT,res.truth_mm(k,1),res.truth_mm(k,2),'p','MarkerSize',11, ...
            'MarkerFaceColor',colors.purple,'MarkerEdgeColor',[1 1 1],'LineWidth',1);
        if isfinite(res.estimated_mm(k,1))
            plot(axT,res.estimated_mm(k,1),res.estimated_mm(k,2),'o','MarkerSize',7, ...
                'MarkerFaceColor',[1 1 1],'MarkerEdgeColor',colors.r1,'LineWidth',1.8);
            plot(axT,res.predicted_mm(k,1),res.predicted_mm(k,2),'^','MarkerSize',8, ...
                'MarkerFaceColor',[1 1 1],'MarkerEdgeColor',colors.r2,'LineWidth',1.6);
            plot(axT,[res.truth_mm(k,1) res.predicted_mm(k,1)], ...
                [res.truth_mm(k,2) res.predicted_mm(k,2)],':','Color',colors.r2,'LineWidth',0.9);
        end
        title(axT,sprintf('轨迹回放 t=%.1fs · 灰=真值 蓝=估计 橙=预测',res.time_s(k)), ...
            'FontSize',10,'Color',colors.ink,'FontWeight','bold');
        axT.XLim = [cx-pcfg.ampX_mm-320, cx+pcfg.ampX_mm+320];
        axT.YLim = [cy-pcfg.ampY_mm-320, cy+pcfg.ampY_mm+320];
    end

    function deleteTrackingOverlay()
        if isempty(trackOverlay), return; end
        for h = trackOverlay
            try
                if isgraphics(h), delete(h); end
            catch
            end
        end
        trackOverlay = [];
    end

    function drawTrackingOverlayOnMain()
        % 在左侧覆盖大图上叠加当前跟踪点：灰真值、紫估计、青预测；只增删
        % overlay 图形对象，不重算覆盖栅格/不重建底图，保证回放实时流畅。
        deleteTrackingOverlay();
        if isempty(trackResult) || ~isvalid(fig) || ~isgraphics(ax), return; end
        res = trackResult;
        k = trackIndex;
        if k < 1 || k > numel(res.time_s), return; end
        hold(ax,'on');
        h = gobjects(1,0);
        h(end+1) = plot(ax,res.truth_mm(:,1),res.truth_mm(:,2),'--', ...
            'Color',[0.32 0.36 0.43],'LineWidth',1.1,'HitTest','off');
        estCol = [0.72 0.16 0.58];
        predCol = [0.00 0.60 0.72];
        validEst = isfinite(res.estimated_mm(:,1));
        if any(validEst)
            h(end+1) = plot(ax,res.estimated_mm(validEst,1),res.estimated_mm(validEst,2),'-', ...
                'Color',estCol,'LineWidth',1.2,'HitTest','off');
            idxPassed = find(validEst & (1:numel(validEst)).' <= k);
            if ~isempty(idxPassed)
                h(end+1) = plot(ax,res.estimated_mm(idxPassed,1),res.estimated_mm(idxPassed,2),'-', ...
                    'Color',estCol,'LineWidth',1.9,'HitTest','off');
            end
        end
        validPred = isfinite(res.predicted_mm(:,1));
        if any(validPred)
            h(end+1) = plot(ax,res.predicted_mm(validPred,1),res.predicted_mm(validPred,2),':', ...
                'Color',predCol,'LineWidth',1.2,'HitTest','off');
        end
        h(end+1) = plot(ax,res.truth_mm(k,1),res.truth_mm(k,2),'p','MarkerSize',12, ...
            'MarkerFaceColor',[0.22 0.24 0.28],'MarkerEdgeColor',[1 1 1],'LineWidth',1.1,'HitTest','off');
        if isfinite(res.estimated_mm(k,1))
            h(end+1) = plot(ax,res.estimated_mm(k,1),res.estimated_mm(k,2),'o','MarkerSize',9, ...
                'MarkerFaceColor',[1 1 1],'MarkerEdgeColor',estCol,'LineWidth',2.1,'HitTest','off');
            h(end+1) = plot(ax,res.predicted_mm(k,1),res.predicted_mm(k,2),'^','MarkerSize',9, ...
                'MarkerFaceColor',[1 1 1],'MarkerEdgeColor',predCol,'LineWidth',1.9,'HitTest','off');
            h(end+1) = plot(ax,[res.estimated_mm(k,1) res.predicted_mm(k,1)], ...
                [res.estimated_mm(k,2) res.predicted_mm(k,2)],'-','Color',predCol,'LineWidth',1.0,'HitTest','off');
            labelPos = [res.truth_mm(k,1)+85, res.truth_mm(k,2)+105];
            h(end+1) = text(ax,labelPos(1),labelPos(2), ...
                sprintf('t=%.1fs 实时跟踪点',res.time_s(k)),'FontSize',8.5,'FontWeight','bold', ...
                'Color',[0.30 0.16 0.38],'BackgroundColor',[1 1 1],'Margin',2,'VerticalAlignment','bottom');
        else
            h(end+1) = text(ax,res.truth_mm(k,1)+85,res.truth_mm(k,2)+105, ...
                sprintf('t=%.1fs 等待航迹建立',res.time_s(k)),'FontSize',8.5,'FontWeight','bold', ...
                'Color',[0.30 0.16 0.38],'BackgroundColor',[1 1 1],'Margin',2,'VerticalAlignment','bottom');
        end
        trackOverlay = h;
        title(ax,'ROI 内覆盖 + 跟踪实时点位：灰真值 / 紫估计 / 青预测', ...
            'Color',colors.ink,'FontWeight','bold','FontSize',11.5);
    end

    function files = exportTrackingLog()
        files = struct();
        if isempty(trackResult)
            uialert(fig,'请先运行跟踪仿真。','导出跟踪日志','Icon','info');
            return;
        end
        try
            files = track.exportLog(trackResult,fullfile(rootDir,'output'));
            ui.footerStatus.Text = ['跟踪串口日志已导出 → ' files.csv ' / ' files.hex];
        catch ME
            uialert(fig,ME.message,'导出跟踪日志失败','Icon','error');
        end
    end

    function r = getTrackingResult()
        r = trackResult;
    end

    function s = getTrackingState()
        n = 0;
        if ~isempty(trackResult), n = numel(trackResult.time_s); end
        s = struct('hasResult',~isempty(trackResult),'index',trackIndex, ...
            'frameCount',n,'playing',trackPlaying,'overlayCount',numel(trackOverlay));
    end

    function s = getSerialState()
        isOpen = ~isempty(trackSerial) && trackSerial.IsOpen;
        if isOpen
            framesSent = trackSerial.FramesSent;
            bytesSent = trackSerial.BytesSent;
            rxBytes = trackSerial.RxBytesReceived;
            dtrReleased = logical(trackSerial.DTRReleased);
            rtsReleased = logical(trackSerial.RTSReleased);
            handshakeWarning = trackSerial.HandshakeWarning;
            bootDelay_s = trackSerial.BootDelay_s;
        else
            framesSent = 0; bytesSent = 0; rxBytes = 0;
            dtrReleased = false; rtsReleased = false; handshakeWarning = ''; bootDelay_s = 0;
        end
        s = struct('enabled',logical(ui.track.serialEnable.Value), ...
            'port',strtrim(char(ui.track.serialPort.Value)),'open',isOpen, ...
            'framesSent',framesSent,'bytesSent',bytesSent,'rxBytes',rxBytes, ...
            'dtrReleased',dtrReleased,'rtsReleased',rtsReleased, ...
            'handshakeWarning',handshakeWarning,'bootDelay_s',bootDelay_s);
    end

    function s = getSerialDetection()
        s = lastSerialDetection;
    end

    function out = ternary(cond,a,b)
        if cond, out = a; else, out = b; end
    end

    function onCloseRequest(varargin)
        % 图窗关闭/Alt+F4/CloseRequestFcn 会传入(src,event)；app.close 也可无参调用。
        % 任何清理异常都不得阻止 delete(fig)，否则用户按关闭键会“退不出去”。
        cruiseOn = false;
        trackPlaying = false;
        try
            if ~isempty(cruiseTimer) && isvalid(cruiseTimer)
                stop(cruiseTimer); delete(cruiseTimer);
            end
        catch
        end
        cruiseTimer = [];
        try
            if ~isempty(trackTimer) && isvalid(trackTimer)
                stop(trackTimer); delete(trackTimer);
            end
        catch
        end
        trackTimer = [];
        try
            closeTrackingSerial(true);
        catch
        end
        try
            if isvalid(fig), delete(fig); end
        catch
        end
    end

    function onKeyPress(src, event)
        try
            if ~isfield(event,'Key'), return; end
            key = event.Key;
            if strcmpi(key,'escape')
                onCloseRequest(src,event);
                return;
            end
            if strcmpi(key,'q') && isfield(event,'Modifier')
                mods = event.Modifier;
                isCtrl = false;
                if iscell(mods)
                    isCtrl = any(strcmpi(mods,'control'));
                elseif ischar(mods) || isstring(mods)
                    isCtrl = any(strcmpi(cellstr(mods),'control'));
                end
                if isCtrl, onCloseRequest(src,event); end
            end
        catch
        end
    end

    function apiClose()
        onCloseRequest(fig, []);
    end

% ======================== 刷新与绘制 ====================================
    function refreshAll()
        if ~isvalid(fig), return; end
        P.radar1 = struct('x',controls.r1x.slider.Value,'y',controls.r1y.slider.Value,'yaw',controls.r1yaw.slider.Value);
        P.radar2 = struct('x',controls.r2x.slider.Value,'y',controls.r2y.slider.Value,'yaw',controls.r2yaw.slider.Value);
        P.target_mm = targetXY;
        [stats,gridOut] = radar.coverageStats(P,P.radar1,P.radar2,P.gridStep_mm);
        report = radar.validateLayout(P.radar1,P.radar2,P);
        tinfo = radar.analyzeTarget(targetXY,P.radar1,P.radar2,P);

        drawMainScene(P,gridOut,targetXY,tinfo,report);
        drawInsetScene(P,report);
        if ~isempty(trackResult)
            drawTrackingOverlayOnMain();
        end

        % KPI
        applyKpiCard(kpi.coverage,sprintf('%.2f%%',100*stats.coverageRatio), ...
            sprintf('覆盖 %.3f m²',stats.coveredArea_m2),sprintf('ROI %.1f m²',stats.roiArea_m2),colors.r1,colors.ink);
        applyKpiCard(kpi.overlap,sprintf('%.2f m²',stats.overlapArea_m2), ...
            sprintf('占覆盖 %.1f%%',100*stats.overlapOverCoverage), ...
            sprintf('有效 %.1f%%',100*stats.usefulOverlapRatio),colors.good,colors.ink);
        applyKpiCard(kpi.blind,sprintf('%.2f%%',100*stats.blindRatio), ...
            sprintf('盲区 %.3f m²',stats.blindArea_m2),sprintf('并集 %.3f m²',stats.coveredArea_m2),colors.warn,colors.ink);
        if report.collision
            gapValue = sprintf('%.2f',report.gap_mm);
            gapDetail = '发生碰撞';
            gapAccent = colors.danger;
        elseif ~report.meetsGap
            gapValue = sprintf('%.2f',report.gap_mm);
            gapDetail = sprintf('要求 ≥ %.1f mm',P.minGap_mm);
            gapAccent = colors.danger;
        elseif ~report.valid
            gapValue = sprintf('%.2f',report.gap_mm);
            gapDetail = '间隙达标';
            gapAccent = colors.danger;
        else
            gapValue = sprintf('%.2f',report.gap_mm);
            gapDetail = sprintf('≥ %.1f mm 达标',P.minGap_mm);
            gapAccent = colors.good;
        end
        if report.valid
            applyKpiCard(kpi.gap,gapValue,gapDetail,'底板内',gapAccent,colors.ink);
        else
            applyKpiCard(kpi.gap,gapValue,gapDetail,'布局非法',gapAccent,colors.dangerDark);
        end

        % 状态卡片
        if report.valid
            bgc = colors.goodBg; accent = colors.good; txtc = colors.goodDark;
            statusTitle = report.statusTitle; statusMsg = report.statusMessage;
        else
            bgc = colors.dangerBg; accent = colors.danger; txtc = colors.dangerDark;
            statusTitle = report.statusTitle; statusMsg = report.statusMessage;
        end
        ui.statusPanel.BackgroundColor = bgc;
        ui.statusAccent.BackgroundColor = accent;
        ui.statusTitle.Text = statusTitle; ui.statusTitle.FontColor = txtc; ui.statusTitle.BackgroundColor = bgc;
        ui.statusMessage.Text = statusMsg; ui.statusMessage.FontColor = txtc; ui.statusMessage.BackgroundColor = bgc;

        if report.valid
            detailSummary.Text = sprintf('间隙 %.2f mm ≥ %.1f mm ✓\nR1 板余量 %.1f · R2 %.1f mm', ...
                report.gap_mm,P.minGap_mm,report.boardMargin_mm(1),report.boardMargin_mm(2));
            detailSummary.FontColor = colors.goodDark;
        else
            detailSummary.Text = report.statusMessage;
            detailSummary.FontColor = colors.dangerDark;
        end

        % 动态目标卡片
        cards = {tinfo.radar1,tinfo.radar2};
        for ii = 1:2
            c = cards{ii};
            if c.detected, tag = '已探测'; ccol = colors.r1; if ii==2, ccol = colors.r2; end
            else, tag = '未探测'; ccol = colors.muted; end
            accentC = colors.r1; if ii==2, accentC = colors.r2; end
            ui.targetCards(ii).header.Text = sprintf('雷达 %d  ·  %s',ii,tag);
            ui.targetCards(ii).header.FontColor = ccol;
            ui.targetCards(ii).panel.HighlightColor = accentC;
            ui.targetCards(ii).panel.BackgroundColor = colors.white;
            ui.targetCards(ii).lines(1).Text = sprintf('局部 x  %+.2f mm',c.local_mm(1));
            ui.targetCards(ii).lines(2).Text = sprintf('局部 y  %+.2f mm',c.local_mm(2));
            ui.targetCards(ii).lines(3).Text = sprintf('距离  %.2f mm',c.range_mm);
            ui.targetCards(ii).lines(4).Text = sprintf('角度  %+.2f°',c.angle_deg);
            ui.targetCards(ii).lines(5).Text = sprintf('回算 (%.2f, %.2f)', ...
                c.global_estimate_mm(1),c.global_estimate_mm(2));
        end
        if tinfo.both_detected
            ui.dualSummary.Text = sprintf('双雷达共识有效  ·  两路全局估计差 %.3e mm  ·  最大绝对误差 %.3e mm', ...
                tinfo.dual_difference_mm,tinfo.dual_max_error_mm);
            ui.dualSummary.FontColor = colors.goodDark;
        elseif tinfo.any_detected
            ui.dualSummary.Text = sprintf('%s  ·  仅 %d 部雷达探测到目标；未探测通道不参与双估计一致性比较。', ...
                tinfo.state,tinfo.both_count);
            ui.dualSummary.FontColor = colors.ink;
        else
            ui.dualSummary.Text = sprintf('%s  ·  两部雷达均未探测到目标（局部读数为几何演示，不是有效量测）。',tinfo.state);
            ui.dualSummary.FontColor = colors.dangerDark;
        end
        ui.bearingLabel.Text = sprintf('云台水平方位角  %+.3f°   （0°=+Y，右为正）',tinfo.bearing_deg);

        state = struct();
        state.P = P;
        state.pose1 = P.radar1; state.pose2 = P.radar2;
        state.target = targetXY;
        state.stats = stats;
        state.grid = gridOut;
        state.validation = report;
        state.targetAnalysis = tinfo;
        state.lastResult = lastResult;
    end

    function drawMainScene(P,gridData,targetXY,tinfo,report)
        cla(ax);
        trackOverlay = [];
        hold(ax,'on');
        ny = size(gridData.category,1); nx = size(gridData.category,2);
        rgb = zeros(ny,nx,3);
        catCols = [colors.r1Only; colors.r2Only; colors.overlapFill; colors.blindFill];
        for cat = 1:4
            mask = gridData.category == cat;
            for ch = 1:3
                plane = rgb(:,:,ch);
                plane(mask) = catCols(cat,ch);
                rgb(:,:,ch) = plane;
            end
        end
        image(ax,'XData',gridData.xEdges([1 end]),'YData',gridData.yEdges([1 end]),'CData',rgb, ...
            'Interpolation','nearest','HitTest','off');
        ax.YDir = 'normal';
        ax.XLim = P.viewX_mm; ax.YLim = P.viewY_mm;
        ax.DataAspectRatio = [1 1 1];
        ax.Color = colors.outside;
        ax.XColor = colors.muted; ax.YColor = colors.muted;
        ax.FontSize = 10; ax.LineWidth = 0.7;
        ax.Box = 'on';
        ax.Layer = 'top';
        grid(ax,'on');
        ax.GridAlpha = 0.10; ax.MinorGridAlpha = 0.04;
        xlabel(ax,'全局 X / mm   → 右为正','Color',colors.muted,'FontSize',10);
        ylabel(ax,'全局 Y / mm   → 前为正','Color',colors.muted,'FontSize',10);
        if isempty(trackResult)
            title(ax,'ROI 内覆盖分区与完整探测边界','Color',colors.ink,'FontWeight','bold','FontSize',12);
        else
            title(ax,'ROI 内覆盖 + 跟踪实时点位：灰真值 / 紫估计 / 青预测','Color',colors.ink,'FontWeight','bold','FontSize',11.5);
        end

        % ROI 与优先走廊边界（可见、可核验，不参与面积分母）
        rx = P.roiX_mm; ry = P.roiY_mm;
        plot(ax,[rx(1) rx(2) rx(2) rx(1) rx(1)],[ry(1) ry(1) ry(2) ry(2) ry(1)], ...
            '-','Color',colors.roiEdge,'LineWidth',1.7,'HitTest','off');
        text(ax,rx(1),ry(2)+80,'监测 ROI（面积统计边界）','FontSize',9,'Color',colors.ink, ...
            'FontWeight','bold','VerticalAlignment','bottom','BackgroundColor',[1 1 1],'Margin',1);

        px = P.priorityX_mm; py = P.priorityY_mm;
        plot(ax,[px(1) px(2) px(2) px(1) px(1)],[py(1) py(1) py(2) py(2) py(1)], ...
            '--','Color',colors.priority,'LineWidth',1.1,'HitTest','off');
        text(ax,px(1)+45,py(2)-170,'优先走廊（有效重叠评价区）','FontSize',8.5, ...
            'Color',colors.priority,'BackgroundColor',[1 1 1],'Margin',1,'VerticalAlignment','top');

        drawSectorOutline(ax,P.radar1,P,colors.r1,'-');
        drawSectorOutline(ax,P.radar2,P,colors.r2,'-');

        V = {report.vertices1,report.vertices2};
        poseList = {P.radar1,P.radar2};
        faceCols = {colors.r1,colors.r2};
        validEdge = {colors.r1Dark,colors.r2Dark};
        for ii = 1:2
            if report.collision || ~report.meetsGap || report.outOfBoard(ii) || ~report.yawInRange(ii)
                ec = colors.danger;
            else
                ec = validEdge{ii};
            end
            v = V{ii};
            patch(ax,'XData',[v(:,1);v(1,1)],'YData',[v(:,2);v(1,2)],'FaceColor',faceCols{ii}, ...
                'EdgeColor',ec,'LineWidth',2.0,'FaceAlpha',0.98,'HitTest','off');
            G = radar.poseToGeometry(poseList{ii},P);
            plot(ax,G.center_mm(1),G.center_mm(2),'o','MarkerSize',4.5, ...
                'MarkerFaceColor',faceCols{ii},'MarkerEdgeColor',[1 1 1],'LineWidth',0.8,'HitTest','off');
            tip = G.center_mm + G.forward * (P.packageLength_mm/2 + 170);
            quiver(ax,G.center_mm(1),G.center_mm(2),tip(1)-G.center_mm(1),tip(2)-G.center_mm(2),0, ...
                'Color',ec,'LineWidth',1.5,'MaxHeadSize',0.65,'HitTest','off');
            plot(ax,G.origin_mm(1),G.origin_mm(2),'o','MarkerSize',4, ...
                'MarkerFaceColor',[1 1 1],'MarkerEdgeColor',ec,'LineWidth',1.1,'HitTest','off');
        end

        gim = P.gimbal_mm(:);
        plot(ax,gim(1),gim(2),'d','MarkerSize',9,'MarkerFaceColor',[0.21 0.27 0.36], ...
            'MarkerEdgeColor',[1 1 1],'LineWidth',0.8,'HitTest','off');
        text(ax,gim(1),gim(2)-180,'云台旋转中心','FontSize',8.5,'Color',colors.ink, ...
            'HorizontalAlignment','center','VerticalAlignment','top','BackgroundColor',[1 1 1],'Margin',1);
        if isempty(trackResult)
            G1 = radar.poseToGeometry(P.radar1,P); G2 = radar.poseToGeometry(P.radar2,P);
            [ds1,ds2] = deal(':', ':');
            if tinfo.radar1.detected, ds1 = '--'; end
            if tinfo.radar2.detected, ds2 = '--'; end
            plot(ax,[G1.origin_mm(1) targetXY(1)],[G1.origin_mm(2) targetXY(2)], ...
                'LineStyle',ds1,'Color',colors.r1,'LineWidth',1.0,'HitTest','off');
            plot(ax,[G2.origin_mm(1) targetXY(1)],[G2.origin_mm(2) targetXY(2)], ...
                'LineStyle',ds2,'Color',colors.r2,'LineWidth',1.0,'HitTest','off');
            plot(ax,[gim(1) targetXY(1)],[gim(2) targetXY(2)],':','Color',colors.purple,'LineWidth',1.0,'HitTest','off');
            plot(ax,targetXY(1),targetXY(2),'p','MarkerSize',13,'MarkerFaceColor',colors.purple, ...
                'MarkerEdgeColor',[1 1 1],'LineWidth',1.1,'HitTest','off');
            text(ax,targetXY(1)+75,targetXY(2)+95, ...
                sprintf('目标  (%.0f, %.0f) mm\n%s',targetXY(1),targetXY(2),tinfo.state), ...
                'FontSize',9,'FontWeight','bold','Color',colors.purple, ...
                'BackgroundColor',[1 1 1],'Margin',3,'VerticalAlignment','bottom');
        end
    end

    function drawSectorOutline(axh,pose,P,color,lineStyle)
        G = radar.poseToGeometry(pose,P);
        h = P.fov_deg/2;
        ang = linspace(-h,h,121);
        outer = G.R * [P.maxRange_mm*sind(ang); P.maxRange_mm*cosd(ang)] + G.origin_mm;
        plot(axh,outer(1,:),outer(2,:),'LineStyle',lineStyle,'Color',color,'LineWidth',1.15,'HitTest','off');
        if P.minRange_mm > 0
            inner = G.R * [P.minRange_mm*sind(ang); P.minRange_mm*cosd(ang)] + G.origin_mm;
            plot(axh,inner(1,:),inner(2,:),'LineStyle',lineStyle,'Color',color,'LineWidth',1.0,'HitTest','off');
        end
        for side = [-h h]
            p0 = G.R * [P.minRange_mm*sind(side); P.minRange_mm*cosd(side)] + G.origin_mm;
            p1 = G.R * [P.maxRange_mm*sind(side); P.maxRange_mm*cosd(side)] + G.origin_mm;
            plot(axh,[p0(1) p1(1)],[p0(2) p1(2)],'LineStyle',lineStyle,'Color',color,'LineWidth',1.05,'HitTest','off');
        end
    end

    function drawInsetScene(P,report)
        cla(insetAx);
        hold(insetAx,'on');
        bx = P.boardX_mm; by = P.boardY_mm;
        insetX = [bx(1)-40, bx(2)+40];
        insetY = [by(1)-100, by(2)+200];
        insetAx.Color = [1 1 1];
        insetAx.XLim = insetX; insetAx.YLim = insetY;
        insetAx.DataAspectRatio = [1 1 1];
        insetAx.XTick = [bx(1) mean(bx) bx(2)];
        insetAx.YTick = [by(1) mean(by) by(2)];
        insetAx.FontSize = 8;
        insetAx.XColor = colors.muted; insetAx.YColor = colors.muted;
        insetAx.Box = 'on'; insetAx.Layer = 'top';
        insetAx.XGrid = 'on'; insetAx.YGrid = 'on'; insetAx.GridAlpha = 0.13;
        insetAx.XMinorGrid = 'off'; insetAx.YMinorGrid = 'off';
        title(insetAx,'安装底板局部坐标 / mm','FontSize',9,'Color',colors.muted,'FontWeight','normal');

        patch(insetAx,'XData',[bx(1) bx(2) bx(2) bx(1)],'YData',[by(1) by(1) by(2) by(2)], ...
            'FaceColor',[0.955 0.970 0.985],'EdgeColor',[0.35 0.44 0.55],'LineWidth',1.3,'HitTest','off');

        V = {report.vertices1,report.vertices2};
        poses = {P.radar1,P.radar2};
        fills = {colors.r1,colors.r2};
        accent = {colors.r1,colors.r2};
        for ii = 1:2
            G = radar.poseToGeometry(poses{ii},P);
            tip = G.center_mm + G.forward * (P.packageLength_mm/2 + 75);
            if report.collision || ~report.meetsGap || report.outOfBoard(ii) || ~report.yawInRange(ii)
                arrowCol = colors.danger;
            else
                arrowCol = accent{ii};
            end
            quiver(insetAx,G.center_mm(1),G.center_mm(2),tip(1)-G.center_mm(1),tip(2)-G.center_mm(2),0, ...
                'Color',arrowCol,'LineWidth',1.6,'MaxHeadSize',0.55,'HitTest','off');
        end
        for ii = 1:2
            v = V{ii};
            G = radar.poseToGeometry(poses{ii},P);
            if report.collision || ~report.meetsGap || report.outOfBoard(ii) || ~report.yawInRange(ii)
                ec = colors.danger;
            else
                ec = accent{ii};
            end
            patch(insetAx,'XData',[v(:,1);v(1,1)],'YData',[v(:,2);v(1,2)],'FaceColor',fills{ii}, ...
                'EdgeColor',ec,'LineWidth',1.9,'FaceAlpha',0.98,'HitTest','off');
            plot(insetAx,G.center_mm(1),G.center_mm(2),'o','MarkerSize',4, ...
                'MarkerFaceColor',fills{ii},'MarkerEdgeColor',[1 1 1],'LineWidth',0.7,'HitTest','off');
            % 标签放在前端箭头附近：初始对称/错位布局下两个标签不会挤在封装后端。
            labelPos = G.origin_mm + G.forward * 72;
            text(insetAx,labelPos(1),labelPos(2),sprintf('R%d',ii),'Color',ec, ...
                'FontSize',9,'FontWeight','bold','HorizontalAlignment','center','BackgroundColor',[1 1 1],'Margin',1);
        end

        gap = report.gap_mm;
        if gap > 1e-8
            [pa,pb] = nearestPoints(V{1},V{2});
            if report.valid, gcol = colors.good; else, gcol = colors.danger; end
            plot(insetAx,[pa(1) pb(1)],[pa(2) pb(2)],'-','Color',gcol,'LineWidth',2.1, ...
                'Marker','o','MarkerSize',3.5,'MarkerFaceColor',gcol,'MarkerEdgeColor',[1 1 1],'HitTest','off');
            mid = (pa + pb)/2;
            text(insetAx,mid(1)+12,mid(2)-60,sprintf('间隙 %.2f mm',gap), ...
                'FontSize',8.5,'FontWeight','bold','Color',gcol,'BackgroundColor',[1 1 1], ...
                'Margin',2,'HorizontalAlignment','left');
        else
            text(insetAx,0,by(2)+45,'封装碰撞：间隙 0 mm','FontSize',9,'FontWeight','bold', ...
                'Color',colors.danger,'HorizontalAlignment','center','BackgroundColor',[1 1 1],'Margin',2);
        end
        insetAx.XLim = insetX; insetAx.YLim = insetY;
    end

    function [pa,pb] = nearestPoints(V1,V2)
        best = inf; pa = V1(1,:); pb = V2(1,:);
        for which = 1:2
            if which == 1, A = V1; B = V2; else, A = V2; B = V1; end
            for i = 1:size(A,1)
                for j = 1:size(B,1)
                    j2 = mod(j,size(B,1)) + 1;
                    seg = B(j2,:) - B(j,:);
                    ll = dot(seg,seg);
                    if ll <= eps
                        t = 0;
                    else
                        t = min(max(dot(A(i,:)-B(j,:),seg)/ll,0),1);
                    end
                    q = B(j,:) + t*seg;
                    d = hypot(A(i,1)-q(1),A(i,2)-q(2));
                    if d < best
                        best = d;
                        if which == 1, pa = A(i,:); pb = q; else, pa = q; pb = A(i,:); end
                    end
                end
            end
        end
    end
end

%% =======================================================================
%                           文件内局部函数
% ========================================================================
function opts = parseOptions(varargin)
opts = struct('Visible','on','InitialLayout','initial','ShowProgress',true);
if mod(nargin,2) ~= 0
    error('radar:InvalidOptions','参数须为名称-值对，例如 ''Visible'',''off''。');
end
for k = 1:2:nargin
    name = varargin{k};
    value = varargin{k+1};
    if ~ischar(name) || ~isfield(opts,name)
        error('radar:InvalidOptions','未知选项：%s。',string(name));
    end
    opts.(name) = value;
end
if ~any(strcmpi(opts.Visible,{'on','off'}))
    error('radar:InvalidOptions','Visible 只能为 ''on'' 或 ''off''。');
end
if ~any(strcmpi(opts.InitialLayout,{'initial','recommended'}))
    error('radar:InvalidOptions','InitialLayout 只能为 ''initial'' 或 ''recommended''。');
end
opts.ShowProgress = logical(opts.ShowProgress);
end

function c = makeColorsLocal()
c = struct();
c.bg = [0.941 0.952 0.966];
c.navy = [0.050 0.094 0.153];
c.navySoft = [0.120 0.194 0.285];
c.white = [1 1 1];
c.ink = [0.090 0.145 0.215];
c.muted = [0.365 0.435 0.530];
c.border = [0.835 0.875 0.915];
c.soft = [0.968 0.977 0.988];
c.outside = [0.958 0.968 0.982];
c.roiEdge = [0.155 0.225 0.335];
c.priority = [0.110 0.490 0.530];
c.r1 = [0.105 0.385 0.835];
c.r1Dark = [0.055 0.235 0.535];
c.r1Only = [0.705 0.825 0.975];
c.r2 = [0.925 0.505 0.105];
c.r2Dark = [0.575 0.280 0.035];
c.r2Only = [0.985 0.825 0.635];
c.overlap = [0.075 0.610 0.420];
c.overlapFill = [0.445 0.800 0.620];
c.blindFill = [0.900 0.902 0.912];
c.warn = [0.895 0.585 0.115];
c.good = [0.065 0.605 0.420];
c.goodDark = [0.035 0.365 0.255];
c.goodBg = [0.920 0.970 0.942];
c.danger = [0.825 0.200 0.155];
c.dangerDark = [0.640 0.075 0.065];
c.dangerBg = [0.995 0.924 0.910];
c.purple = [0.465 0.185 0.660];
end
