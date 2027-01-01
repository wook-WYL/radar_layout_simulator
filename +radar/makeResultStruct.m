function S = makeResultStruct(P, pose1, pose2)
%MAKERESULTSTRUCT 将当前参数、姿态、统计、约束和目标换算冻结为可导出快照。
radar.validateParams(P);
if nargin < 2 || isempty(pose1), pose1 = P.radar1; end
if nargin < 3 || isempty(pose2), pose2 = P.radar2; end
stats = radar.coverageStats(P, pose1, pose2, P.gridStep_mm);
report = radar.validateLayout(pose1, pose2, P);
target = P.target_mm(:);
G1 = radar.poseToGeometry(pose1,P);
G2 = radar.poseToGeometry(pose2,P);
V1 = radar.rectVertices(pose1,P);
V2 = radar.rectVertices(pose2,P);

S = struct();
S.schema = 'radar-layout-result/v1';
S.generated_at = datestr(now,'yyyy-mm-dd HH:MM:SS');
S.units = struct('length','mm','angle','deg');
S.conventions = struct( ...
    'global','X right, Y forward; origin is the installation-area center / gimbal reference by default', ...
    'yaw','0 deg points +Y; positive rotates clockwise toward global +X (right)', ...
    'local','x right, y forward, origin is the package front-face center', ...
    'sensorOriginMode',P.sensorOriginMode, ...
    'frontOffsetFromCenter_mm',P.packageLength_mm/2, ...
    'protocol',sprintf('xSign=%+d, ySign=%+d (raw X positive=right, raw Y positive=forward; calibrate on hardware)', ...
                       P.protocol.xSign,P.protocol.ySign));
S.model = struct('packageLength_mm',P.packageLength_mm, ...
    'packageWidth_mm',P.packageWidth_mm,'minimumGap_mm',P.minGap_mm, ...
    'fov_deg',P.fov_deg,'verticalFovNote_deg',P.verticalFov_deg, ...
    'minRange_mm',P.minRange_mm,'maxRange_mm',P.maxRange_mm, ...
    'boardX_mm',P.boardX_mm,'boardY_mm',P.boardY_mm, ...
    'roiX_mm',P.roiX_mm,'roiY_mm',P.roiY_mm, ...
    'priorityX_mm',P.priorityX_mm,'priorityY_mm',P.priorityY_mm, ...
    'gridStep_mm',P.gridStep_mm, ...
    'assumptionNote','Min/max range and 2D FOV are simulation assumptions, not guaranteed specifications.');
S.layout = struct();
S.layout.radar1 = describeRadar(pose1,G1,V1,report,1);
S.layout.radar2 = describeRadar(pose2,G2,V2,report,2);
S.layout.gap_mm = report.gap_mm;
S.layout.requiredGap_mm = P.minGap_mm;
S.layout.gapMargin_mm = report.gapMargin_mm;
S.layout.valid = report.valid;
S.layout.collision = report.collision;
S.layout.center_distance_mm = hypot(pose2.x-pose1.x,pose2.y-pose1.y);
S.layout.boardX_mm = P.boardX_mm;
S.layout.boardY_mm = P.boardY_mm;
S.layout.messages = report.messages;
S.coverage = stats;
S.score = radar.scoreLayout(stats,P);
S.scoreValid = report.valid;
S.scoreFormula = 'w_coverage*CoverageRatio - w_blind*BlindRatio + w_usefulOverlap*UsefulOverlapRatio';
S.scoreWeights = P.weights;
S.target = radar.analyzeTarget(target,pose1,pose2,P);
S.parameters = P;
S.parameters.radar1 = pose1;
S.parameters.radar2 = pose2;
S.parameters.target_mm = target;
end

function R = describeRadar(pose,G,V,report,index)
R = struct();
R.center_mm = [pose.x pose.y];
R.yaw_deg = pose.yaw;
R.sensor_origin_mm = G.origin_mm.';
R.forward_unit = G.forward.';
R.vertices_mm = V;
R.gap_mm = report.gap_mm;
R.within_board = ~report.outOfBoard(index);
R.board_margin_mm = report.boardMargin_mm(index);
R.board_violation_mm = report.boardViolation_mm(index);
R.yaw_in_range = report.yawInRange(index);
end
