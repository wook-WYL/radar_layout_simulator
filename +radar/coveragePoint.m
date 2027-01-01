function [inside, info] = coveragePoint(globalPoint, pose, P)
%COVERAGEPOINT 单点探测判定及相对该雷达的局部量。
%   返回 inside 仅由 radar.coveragePoints 的统一条件决定；info 同时给出
%   局部 x/y、距离、角度、是否满足距离/角度分项，供 GUI 与报告使用。
wasColumn = size(globalPoint,2) == 1 && numel(globalPoint) == 2;
assert(wasColumn || (isnumeric(globalPoint) && isequal(size(globalPoint),[1 2])), ...
    'radar:InvalidPoint', 'globalPoint 须为 2x1（或 1x2 单点）数值向量。');
assert(all(isfinite(globalPoint(:))), 'radar:InvalidPoint', 'globalPoint 不得含 NaN/Inf。');
point = reshape(globalPoint, 1, 2);
[inside, range, angle, lx, ly] = radar.coveragePoints(point(1), point(2), pose, P);
G = radar.poseToGeometry(pose, P);
info = struct();
info.local_mm = [lx; ly];
info.range_mm = range;
info.angle_deg = angle;
info.origin_mm = G.origin_mm;
info.rangeOk = range >= P.minRange_mm - 1e-9*max(1,P.maxRange_mm) && ...
               range <= P.maxRange_mm + 1e-9*max(1,P.maxRange_mm);
info.angleOk = abs(angle) <= P.fov_deg/2 + 1e-9;
info.inside = logical(inside);
end
