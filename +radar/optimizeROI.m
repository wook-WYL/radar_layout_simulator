function result = optimizeROI(P, pose1, pose2)
%OPTIMIZEROI 在给定布局下选择合理监测 ROI 尺寸（v3）。
%   设计原则（避免“把ROI缩得越小、覆盖率越好看”的游戏）：
%   1) ROI 为关于 priority 中心对称的轴对齐矩形 [xSym-W/2,xSym+W/2]×[yMin,yMin+D]；
%   2) 必须完整包含优先目标走廊 P.priorityX/Y；
%   3) 四个 ROI 角点的水平方位必须位于270°舵机可达范围（默认±135°）内；
%   4) 并集覆盖率 coverageRatio >= P.roiSearch.minCoverageRatio（默认98.5%）；
%   5) 在满足以上条件时，最大化“实际被至少一部雷达覆盖的绝对面积”
%      coveredArea（m²），而不是最大化比例；相等时取覆盖率更高/面积更小者。
%   候选 W/D 在 P.roiSearch 指定范围内按宽度/深度步长枚举。这是确定性工程
%   启发式，不保证全局数学最优；结论依赖布局/权重/质量阈值假设。
if nargin < 1 || isempty(P), P = radar.defaultParams(); end
if nargin < 2 || isempty(pose1), pose1 = P.radar1; end
if nargin < 3 || isempty(pose2), pose2 = P.radar2; end
radar.validateParams(P);
S = P.roiSearch;
step = P.gridStep_mm;
xSym = mean(P.priorityX_mm);
yStart = S.yMin_mm;
widths = S.widthMin_mm : S.widthStep_mm : S.widthMax_mm;
depths = S.depthMin_mm : S.depthStep_mm : S.depthMax_mm;
assert(~isempty(widths) && ~isempty(depths), 'radar:InvalidROISearch','ROI候选集合不能为空。');
maxW = max(widths); maxD = max(depths);
nx = round(maxW/step); ny = round(maxD/step);
xlow = xSym - maxW/2;
xc = xlow + (0:nx-1)*step + step/2;
yc = yStart + (0:ny-1)*step + step/2;
[X,Y] = meshgrid(xc,yc);
cov1 = radar.coveragePoints(X,Y,pose1,P);
cov2 = radar.coveragePoints(X,Y,pose2,P);
coveredMask = cov1 | cov2;
overlapMask = cov1 & cov2;
Icov = integralImage(coveredMask);
Iover = integralImage(overlapMask);
cellArea = step^2;
G = gimbal.defaultConfig();

bestUtility = -Inf; bestCovRatio = -Inf; bestArea = Inf; best = [];
candidatesEvaluated = 0; feasibleCount = 0;
for W = widths
    ix1 = round((xSym-W/2-xlow)/step);   % 0-based integral boundary
    ix2 = ix1 + round(W/step);
    assert(ix1 >= 0 && ix2 <= nx, 'radar:InvalidROISearch','候选宽度超出预计算范围。');
    for D = depths
        candidatesEvaluated = candidatesEvaluated + 1;
        iy1 = 0;
        iy2 = round(D/step);
        if iy2 > ny, continue; end
        % 必须完整包含优先目标走廊
        containsPriority = P.priorityX_mm(1) >= xSym-W/2-1e-9 && ...
            P.priorityX_mm(2) <= xSym+W/2+1e-9 && ...
            P.priorityY_mm(1) >= yStart-1e-9 && P.priorityY_mm(2) <= yStart+D+1e-9;
        if ~containsPriority, continue; end
        % ROI 所有角点必须在水平270°舵机的可达方位范围
        corners = [xSym-W/2 xSym-W/2 xSym+W/2 xSym+W/2; ...
                   yStart yStart+D yStart yStart+D];
        bearings = atan2d(corners(1,:)-P.gimbal_mm(1), corners(2,:)-P.gimbal_mm(2));
        if any(bearings < G.bearingRange_deg(1)-1e-9 | ...
               bearings > G.bearingRange_deg(2)+1e-9)
            continue;
        end
        nCells = round(W/step)*round(D/step);
        area_mm2 = nCells*cellArea;
        covered_mm2 = rectSum(Icov,ix1,ix2,iy1,iy2)*cellArea;
        covRatio = covered_mm2/area_mm2;
        if covRatio < S.minCoverageRatio - 1e-12, continue; end
        feasibleCount = feasibleCount + 1;
        covered_m2 = covered_mm2/1e6;
        % 主目标：绝对覆盖面积最大；次目标：覆盖率更高；再次：ROI更紧凑。
        if covered_m2 > bestUtility + 1e-9 || ...
           (abs(covered_m2-bestUtility) <= 1e-9 && covRatio > bestCovRatio + 1e-12) || ...
           (abs(covered_m2-bestUtility) <= 1e-9 && abs(covRatio-bestCovRatio) <= 1e-12 && ...
            area_mm2 < bestArea)
            bestUtility = covered_m2; bestCovRatio = covRatio; bestArea = area_mm2;
            best = struct('W',W,'D',D,'covered_m2',covered_m2,'covRatio',covRatio, ...
                'area_mm2',area_mm2,'overlap_mm2', ...
                rectSum(Iover,ix1,ix2,iy1,iy2)*cellArea);
        end
    end
end
if isempty(best)
    error('radar:NoFeasibleROI', ...
        ['没有候选满足 ROI 需包含优先走廊、角点可由水平270°舵机覆盖、' ...
         '且覆盖率>=%.3f%%；可放宽 minCoverageRatio 或搜索范围。'], ...
        100*S.minCoverageRatio);
end

Pbest = P;
Pbest.roiX_mm = [xSym-best.W/2, xSym+best.W/2];
Pbest.roiY_mm = [yStart, yStart+best.D];
radar.validateParams(Pbest);
bestStats = radar.coverageStats(Pbest,pose1,pose2,step);
if abs(bestStats.coveredArea_m2-best.covered_m2) > 1e-6
    error('radar:ROISearchMismatch','ROI搜索覆盖面积与coverageStats复算不一致。');
end
result = struct();
result.roiX_mm = Pbest.roiX_mm;
result.roiY_mm = Pbest.roiY_mm;
result.roiWidth_mm = best.W;
result.roiDepth_mm = best.D;
result.roiArea_m2 = bestStats.roiArea_m2;
result.bestStats = bestStats;
result.bestScore = radar.scoreLayout(bestStats,Pbest);
result.objective = 'maximize coveredArea (m2) subject to contains priority corridor, servo-reachable corners, coverageRatio>=minCoverageRatio';
result.minCoverageRatio = S.minCoverageRatio;
result.coverageRatio = bestStats.coverageRatio;
result.blindRatio = bestStats.blindRatio;
result.coveredArea_m2 = bestStats.coveredArea_m2;
result.overlapArea_m2 = bestStats.overlapArea_m2;
result.blindArea_m2 = bestStats.blindArea_m2;
result.usefulOverlapRatio = bestStats.usefulOverlapRatio;
result.candidatesEvaluated = candidatesEvaluated;
result.feasibleCount = feasibleCount;
result.widthCandidates = widths;
result.depthCandidates = depths;
result.P = Pbest;
end

function I = integralImage(mask)
% 二维前缀和的补零积分图，用于O(1)矩形区域计数。
M = double(mask);
I = zeros(size(M,1)+1, size(M,2)+1);
I(2:end,2:end) = cumsum(cumsum(M,1),2);
end

function s = rectSum(I,x1,x2,y1,y2)
% 0-based 矩形边界 [x1,x2) × [y1,y2) 在前缀和上的和。
s = I(y2+1,x2+1) - I(y1+1,x2+1) - I(y2+1,x1+1) + I(y1+1,x1+1);
end
