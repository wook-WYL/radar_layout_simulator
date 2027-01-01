function [stats, grid] = coverageStats(P, pose1, pose2, gridStep_mm)
%COVERAGESTATS 在显式监测 ROI 内用统一栅格计算覆盖/重叠/盲区面积与比例。
%   [stats, grid] = radar.coverageStats(P, pose1, pose2, gridStep_mm)
%   pose1/pose2 可省略（使用 P.radar1/2），gridStep 可省略（使用 P.gridStep_mm）。
%   面积单位为 mm²（另附 m² 字段），比例均为 0..1 的小数。
%   ROI 与优先区边界必须落在栅格边上，否则报错，避免半个栅格造成含混。
radar.validateParams(P);
if nargin < 2 || isempty(pose1), pose1 = P.radar1; end
if nargin < 3 || isempty(pose2), pose2 = P.radar2; end
if nargin < 4 || isempty(gridStep_mm), gridStep_mm = P.gridStep_mm; end
assert(isnumeric(gridStep_mm) && isscalar(gridStep_mm) && isfinite(gridStep_mm) && gridStep_mm > 0, ...
    'radar:InvalidGrid', 'gridStep_mm 必须为正有限标量。');

nx = alignedCount(P.roiX_mm, gridStep_mm, 'roiX_mm');
ny = alignedCount(P.roiY_mm, gridStep_mm, 'roiY_mm');
xEdges = P.roiX_mm(1) + (0:nx) * gridStep_mm;
yEdges = P.roiY_mm(1) + (0:ny) * gridStep_mm;
xc = xEdges(1:end-1) + gridStep_mm/2;
yc = yEdges(1:end-1) + gridStep_mm/2;
[X, Y] = meshgrid(xc, yc);

[cov1, ~, ~] = radar.coveragePoints(X, Y, pose1, P);
[cov2, ~, ~] = radar.coveragePoints(X, Y, pose2, P);
overlap = cov1 & cov2;
covered = cov1 | cov2;
blind = ~covered;

cellArea = gridStep_mm^2;
nCells = nx * ny;
roiArea = nCells * cellArea;
radar1Area = nnz(cov1) * cellArea;
radar2Area = nnz(cov2) * cellArea;
coveredArea = nnz(covered) * cellArea;
overlapArea = nnz(overlap) * cellArea;
blindArea = nnz(blind) * cellArea;

stats = struct();
stats.gridStep_mm = gridStep_mm;
stats.numCells = nCells;
stats.roiArea_mm2 = roiArea;
stats.radar1Area_mm2 = radar1Area;
stats.radar2Area_mm2 = radar2Area;
stats.coveredArea_mm2 = coveredArea;
stats.overlapArea_mm2 = overlapArea;
stats.blindArea_mm2 = blindArea;
stats.roiArea_m2 = roiArea / 1e6;
stats.radar1Area_m2 = radar1Area / 1e6;
stats.radar2Area_m2 = radar2Area / 1e6;
stats.coveredArea_m2 = coveredArea / 1e6;
stats.overlapArea_m2 = overlapArea / 1e6;
stats.blindArea_m2 = blindArea / 1e6;
stats.coverageRatio = coveredArea / roiArea;
stats.blindRatio = blindArea / roiArea;
stats.overlapRatio_roi = overlapArea / roiArea;
if coveredArea > 0
    stats.overlapOverCoverage = overlapArea / coveredArea;
else
    stats.overlapOverCoverage = 0;
end

% 优先区（目标运动走廊）必须与统计栅格对齐，以整格作为面积单元。
ix0 = alignedIndex(P.priorityX_mm(1), P.roiX_mm(1), gridStep_mm) + 1;
ix1 = alignedIndex(P.priorityX_mm(2), P.roiX_mm(1), gridStep_mm);
iy0 = alignedIndex(P.priorityY_mm(1), P.roiY_mm(1), gridStep_mm) + 1;
iy1 = alignedIndex(P.priorityY_mm(2), P.roiY_mm(1), gridStep_mm);
assert(ix0 >= 1 && ix1 <= nx && iy0 >= 1 && iy1 <= ny && ix0 <= ix1 && iy0 <= iy1, ...
    'radar:InvalidGrid', '优先区须位于 ROI 内并与栅格对齐。');
priorityMask = false(ny, nx);
priorityMask(iy0:iy1, ix0:ix1) = true;
priorityCells = nnz(priorityMask);
priorityArea_mm2 = priorityCells * cellArea;
priorityOverlapArea_mm2 = nnz(overlap & priorityMask) * cellArea;
priorityCoveredArea_mm2 = nnz(covered & priorityMask) * cellArea;
stats.priorityArea_mm2 = priorityArea_mm2;
stats.priorityArea_m2 = priorityArea_mm2 / 1e6;
stats.priorityCoveredArea_mm2 = priorityCoveredArea_mm2;
stats.priorityCoveredArea_m2 = priorityCoveredArea_mm2 / 1e6;
stats.priorityOverlapArea_mm2 = priorityOverlapArea_mm2;
stats.priorityOverlapArea_m2 = priorityOverlapArea_mm2 / 1e6;
stats.priorityCoverageRatio = priorityCoveredArea_mm2 / priorityArea_mm2;
stats.usefulOverlapRatio = priorityOverlapArea_mm2 / priorityArea_mm2;

if nargout > 1
    category = zeros(ny, nx, 'uint8');
    category(cov1 & ~cov2) = 1;  % 仅雷达1
    category(cov2 & ~cov1) = 2;  % 仅雷达2
    category(overlap) = 3;       % 双雷达重叠
    category(blind) = 4;         % ROI 内盲区
    grid = struct();
    grid.X = X;
    grid.Y = Y;
    grid.xEdges = xEdges;
    grid.yEdges = yEdges;
    grid.gridStep_mm = gridStep_mm;
    grid.cov1 = cov1;
    grid.cov2 = cov2;
    grid.covered = covered;
    grid.overlap = overlap;
    grid.blind = blind;
    grid.category = category;
    grid.priorityMask = priorityMask;
end
end

function n = alignedCount(limits, step, name)
assert(all(isfinite(limits)) && numel(limits) == 2 && limits(1) < limits(2), ...
    'radar:InvalidGrid', '%s 必须是有限递增区间。', name);
span = limits(2) - limits(1);
nReal = span / step;
assert(abs(nReal - round(nReal)) <= 1e-8 * max(1, abs(nReal)), 'radar:InvalidGrid', ...
    '%s 的跨度 %.6g mm 不能被栅格步长 %.6g mm 整除。', name, span, step);
n = round(nReal);
assert(n >= 1, 'radar:InvalidGrid', '%s 至少需要一个统计栅格。', name);
end

function k = alignedIndex(value, origin, step)
kReal = (value - origin) / step;
assert(abs(kReal - round(kReal)) <= 1e-8 * max(1, abs(kReal)), 'radar:InvalidGrid', ...
    '优先区/ROI 边界 %.6g mm 未落在统计栅格上。', value);
k = round(kReal);
end
