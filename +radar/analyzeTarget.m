function T = analyzeTarget(targetYX, pose1, pose2, P)
%ANALYZETARGET 同一全局目标的局部坐标、探测状态、双雷达一致性与云台方位角。
targetYX = targetYX(:);
assert(numel(targetYX) == 2 && all(isfinite(targetYX)), 'radar:InvalidTarget', ...
    '目标须为有限 [X;Y] 全局坐标（mm）。');
[inside1, info1] = radar.coveragePoint(targetYX, pose1, P);
[inside2, info2] = radar.coveragePoint(targetYX, pose2, P);
gEst1 = radar.localToGlobal(info1.local_mm, pose1, P);
gEst2 = radar.localToGlobal(info2.local_mm, pose2, P);

r1 = struct('detected',logical(inside1), 'local_mm',info1.local_mm.', ...
    'range_mm',info1.range_mm, 'angle_deg',info1.angle_deg, ...
    'range_ok',info1.rangeOk, 'angle_ok',info1.angleOk, ...
    'global_estimate_mm',gEst1.', 'global_error_mm',norm(gEst1-targetYX));
r2 = struct('detected',logical(inside2), 'local_mm',info2.local_mm.', ...
    'range_mm',info2.range_mm, 'angle_deg',info2.angle_deg, ...
    'range_ok',info2.rangeOk, 'angle_ok',info2.angleOk, ...
    'global_estimate_mm',gEst2.', 'global_error_mm',norm(gEst2-targetYX));

both = inside1 && inside2;
T = struct();
T.target_global_mm = targetYX.';
T.radar1 = r1;
T.radar2 = r2;
T.both_detected = logical(both);
T.any_detected = logical(inside1 || inside2);
T.state = '';
if inside1 && inside2
    T.state = '双雷达重叠覆盖';
elseif inside1
    T.state = '仅雷达1覆盖';
elseif inside2
    T.state = '仅雷达2覆盖';
else
    T.state = '双雷达盲区';
end
T.both_count = nnz([inside1 inside2]);
T.bearing_deg = radar.gimbalBearing(targetYX, P);
if both
    T.dual_global_estimate_mm = (gEst1 + gEst2).' / 2;
    T.dual_difference_mm = norm(gEst1-gEst2);
    T.dual_max_error_mm = max(norm(gEst1-targetYX),norm(gEst2-targetYX));
else
    T.dual_global_estimate_mm = [];
    T.dual_difference_mm = [];
    T.dual_max_error_mm = [];
end
end
