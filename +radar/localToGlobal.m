function globalPoint = localToGlobal(localPoint, pose, P)
%LOCALTOGLOBAL 雷达局部坐标（探测原点 O 为原点）转全局坐标（mm）。
%   P_global = O + R * P_local, O = C + R*[0; L/2]。
%   localPoint 可为 2x1 或 Nx2；输出形状与输入一致。
wasColumn = size(localPoint,2) == 1 && numel(localPoint) == 2;
assert(wasColumn || (isnumeric(localPoint) && size(localPoint,2) == 2), ...
    'radar:InvalidPoint', 'localPoint 须为 2x1 或 Nx2 数值矩阵。');
assert(all(isfinite(localPoint(:))), 'radar:InvalidPoint', 'localPoint 不得含 NaN/Inf。');
G = radar.poseToGeometry(pose, P);
if wasColumn
    globalPoint = G.origin_mm + G.R * localPoint;
else
    globalPoint = (G.R * localPoint.').' + G.origin_mm.';
end
end
