function G = poseToGeometry(pose, P)
%POSETOGEOMETRY 从单个安装姿态导出所有几何量，是封装/探测原点唯一的桥。
%   pose.x/y 为封装几何中心（全局 mm），pose.yaw 为安装偏航角（deg）。
%   探测原点固定为封装前端面中心：
%       origin = center + R*[0; packageLength/2]
%   所有覆盖判定、扇形绘图和坐标换算都必须使用本函数给出的 origin/R。
assert(isstruct(pose) && isscalar(pose) && all(isfield(pose, {'x','y','yaw'})), ...
    'radar:InvalidPose', 'pose 必须是含 x/y/yaw 的标量 struct。');
assert(strcmpi(P.sensorOriginMode, 'frontCenter'), 'radar:InvalidOriginMode', ...
    '仅支持 frontCenter 探测原点；不能与封装中心混用。');
vals = [pose.x pose.y pose.yaw];
assert(isnumeric(vals) && numel(vals) == 3 && all(isfinite(vals)), ...
    'radar:InvalidPose', 'pose.x/y/yaw 必须是有限实数。');
assert(isfinite(P.packageLength_mm) && P.packageLength_mm > 0, ...
    'radar:InvalidPackage', 'packageLength_mm 必须为正。');

R = radar.rotateYaw(pose.yaw);
center = [pose.x; pose.y];
frontOffset = R * [0; P.packageLength_mm / 2];
origin = center + frontOffset;

G = struct();
G.center_mm = center;
G.origin_mm = origin;           % 封装前端面中心，也是探测/局部坐标原点
G.frontOffset_mm = frontOffset; % 从几何中心到探测原点的全局向量
G.R = R;
G.yaw_deg = pose.yaw;
G.right = R(:, 1);              % 局部 +x 的全局方向
G.forward = R(:, 2);            % 局部 +y 的全局方向（安装朝向）
G.heading_deg = atan2d(G.forward(2), G.forward(1)); % 仅用于绘图，标准极角
end
