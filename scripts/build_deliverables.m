function result = build_deliverables()
%BUILD_DELIVERABLES 重建 v2 推荐参数、备选对比、跟踪串口日志与最终 GUI 截图。
% 仅基础 MATLAB；从项目根目录执行：
%   addpath('scripts'); build_deliverables;
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(rootDir);
oldDir = pwd;
cleanupDir = onCleanup(@() cd(oldDir)); %#ok<NASGU>
cd(rootDir);
if ~exist(fullfile(rootDir,'screenshots'),'dir'), mkdir(fullfile(rootDir,'screenshots')); end
if ~exist(fullfile(rootDir,'output'),'dir'), mkdir(fullfile(rootDir,'output')); end

P = radar.defaultParams();
r = radar.optimizeLayout(P);
saved = radar.saveRecommendation(r,P,rootDir);
% v3：ROI尺寸优化结果及与旧默认ROI（[-3000,3000]x[0,6000]）的对比。
roiResult = radar.optimizeROI(P,r.bestPose1,r.bestPose2);
Pold = P;
Pold.roiX_mm = [-3000 3000];
Pold.roiY_mm = [0 6000];
roiResult.legacyV2_ROI = struct('roiX_mm',Pold.roiX_mm,'roiY_mm',Pold.roiY_mm);
roiResult.legacyV2_stats = radar.coverageStats(Pold,r.bestPose1,r.bestPose2,P.gridStep_mm);
writeUtf8(fullfile(rootDir,'output','roi_optimization.json'), ...
    jsonencode(roiResult,'PrettyPrint',true));

% 保存一份覆盖优先权重的 Pareto 备选，供报告解释“权重改变取舍”。
Palt = P;
Palt.weights = struct('coverage',1,'blind',0,'usefulOverlap',0);
alt = radar.optimizeLayout(Palt);
alternative = struct();
alternative.note = '若只看 ROI 覆盖率，将 w=[1 0 0]；该解覆盖率更高，但优先走廊有效重叠明显低于平衡推荐。';
alternative.weights = Palt.weights;
alternative.pose1 = alt.bestPose1;
alternative.pose2 = alt.bestPose2;
alternative.gap_mm = alt.bestReport.gap_mm;
alternative.coverageRatio = alt.bestStats.coverageRatio;
alternative.blindRatio = alt.bestStats.blindRatio;
alternative.overlapOverCoverage = alt.bestStats.overlapOverCoverage;
alternative.usefulOverlapRatio = alt.bestStats.usefulOverlapRatio;
alternative.coveredArea_m2 = alt.bestStats.coveredArea_m2;
alternative.overlapArea_m2 = alt.bestStats.overlapArea_m2;
alternative.blindArea_m2 = alt.bestStats.blindArea_m2;
alternative.score = alt.bestScore;
writeUtf8(fullfile(rootDir,'output','optimizer_alternatives.json'), ...
    jsonencode(alternative,'PrettyPrint',true));

% 跟踪/串口闭环演示（使用推荐布局，原始帧走官方30字节编解码与虚拟下位机）。
% GUI 每次运行随机路径；构建产物为了可复现，显式固定 pathSeed=20261218。
Prec = P;
Prec.radar1 = r.bestPose1;
Prec.radar2 = r.bestPose2;
tr = track.simulate(Prec,struct('pathSeed',20261218));
trackLog = track.exportLog(tr,fullfile(rootDir,'output'));
firstValid = find(tr.commandValid,1);
firstAck = find(tr.ackOk,1);
tSummary = struct();
tSummary.note = '推荐布局 + v4放大可调随机路径（默认包络X[-2800,2800]×Y[600,4500]mm、速度倍率0.70）固定演示seed=20261218（GUI默认每次自动随机）；10Hz官方帧；双雷达同帧融合、Kalman、预测、270°舵机与CRC/ACK回环。';
tSummary.pathSeed = tr.pathSeed;
tSummary.randomizedPath = tr.randomizedPath;
tSummary.pathConfig = tr.pathConfig;
tSummary.metrics = tr.metrics;
tSummary.finalTracker = tr.finalTracker;
tSummary.firstCommandFrameHex = gimbal.hexString(tr.commandFrames(firstValid,:));
tSummary.firstAckFrameHex = gimbal.hexString(tr.ackFrames(firstAck,:));
tSummary.stopFrameHex = gimbal.hexString(tr.stopFrame);
tSummary.stopAckFrameHex = gimbal.hexString(tr.stopAckFrame);
tSummary.rawFrameExample = gimbal.hexString(tr.rawFrame1(find(tr.detected1,1),:));
tSummary.trackingStatusCounts = struct( ...
    'tracking',nnz(strcmp(tr.trackingStatus,'tracking')), ...
    'coasting',nnz(strcmp(tr.trackingStatus,'coasting')), ...
    'lost',nnz(strcmp(tr.trackingStatus,'lost')));
writeUtf8(fullfile(rootDir,'output','tracking_demo.json'), ...
    jsonencode(tSummary,'PrettyPrint',true));

% 最终界面截图（Visible off 下 exportapp 仍按完整 1560x932 布局渲染）。
shots = {'01_overview_initial.png','02_target_coordinates.png', ...
         '03_optimized_layout.png','04_optimization_result.png', ...
         '05_tracking_serial.png','06_trajectory_params.png','07_model_notes.png'};
app = radar_layout_simulator('Visible','off','ShowProgress',false);
cleanupApp = onCleanup(@() closeQuietly(app)); %#ok<NASGU>
drawnow; pause(0.35);
exportapp(app.figure,fullfile(rootDir,'screenshots',shots{1}));
app.ui.tabGroup.SelectedTab = app.ui.tabs(2);
drawnow; pause(0.2);
exportapp(app.figure,fullfile(rootDir,'screenshots',shots{2}));
app.ui.tabGroup.SelectedTab = app.ui.tabs(3);
drawnow; pause(0.1);
rapp = app.optimize();
drawnow; pause(0.3);
exportapp(app.figure,fullfile(rootDir,'screenshots',shots{4}));
app.ui.tabGroup.SelectedTab = app.ui.tabs(1);
drawnow; pause(0.25);
exportapp(app.figure,fullfile(rootDir,'screenshots',shots{3}));
app.ui.tabGroup.SelectedTab = app.ui.tabs(4);
app.runTracking();
pause(1.25); drawnow;
app.toggleTrackingPlayback();
pause(0.18); drawnow;
exportapp(app.figure,fullfile(rootDir,'screenshots',shots{5}));
app.ui.tabGroup.SelectedTab = app.ui.tabs(5);
drawnow; pause(0.2);
exportapp(app.figure,fullfile(rootDir,'screenshots',shots{6}));
app.ui.tabGroup.SelectedTab = app.ui.tabs(6);
drawnow; pause(0.2);
exportapp(app.figure,fullfile(rootDir,'screenshots',shots{7}));
app.close();
clear cleanupApp cleanupDir;

result = struct();
result.recommendation = r;
result.saved = saved;
result.alternative = alternative;
result.roi = roiResult;
result.guiScore = rapp.bestScore;
result.trackingMetrics = tr.metrics;
result.trackingLog = trackLog;
result.screenshots = cellfun(@(name) fullfile(rootDir,'screenshots',name),shots,'UniformOutput',false);
fprintf('DELIVERABLES_BUILT score=%.6f gap=%.4f matlab=%s\n',r.bestScore,r.bestReport.gap_mm,version('-release'));
end

function writeUtf8(path, txt)
fid = fopen(path,'w','n','UTF-8');
assert(fid >= 0, 'radar:CannotWrite', '无法写入 %s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fwrite(fid,txt,'char');
end

function closeQuietly(app)
try
    if isvalid(app.figure), app.close(); end
catch
end
end
