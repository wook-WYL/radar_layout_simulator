function localPoint = globalToLocal(globalPoint, pose, P)
%GLOBALTOLOCAL 全局坐标转雷达局部坐标（mm，探测原点 O 为原点）。
%   P_local = R' * (P_global - O), O = C + R*[0; L/2]。
%   globalPoint 可为 2x1 或 Nx2；输出形状与输入一致。
wasColumn = size(globalPoint,2) == 1 && numel(globalPoint) == 2;
assert(wasColumn || (isnumeric(globalPoint) && size(globalPoint,2) == 2), ...
    'radar:InvalidPoint', 'globalPoint 须为 2x1 或 Nx2 数值矩阵。');
assert(all(isfinite(globalPoint(:))), 'radar:InvalidPoint', 'globalPoint 不得含 NaN/Inf。');
G = radar.poseToGeometry(pose, P);
if wasColumn
    localPoint = G.R.' * (globalPoint - G.origin_mm);
else
    localPoint = (globalPoint - G.origin_mm.') * G.R;
end
end
