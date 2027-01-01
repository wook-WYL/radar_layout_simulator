function bearing_deg = gimbalBearing(targetYX, P)
%GIMBALBEARING 目标相对云台中心的水平方位角（deg）。
%   bearing = atan2d(Xt-Xcamera, Yt-Ycamera)
%   0°=正前方 +Y，正值向右，范围 (-180, 180]。
targetYX = targetYX(:);
assert(numel(targetYX) == 2 && all(isfinite(targetYX)), 'radar:InvalidTarget', ...
    '目标须为有限 [X;Y]。');
center = P.gimbal_mm(:);
assert(numel(center) == 2 && all(isfinite(center)), 'radar:InvalidParams', ...
    'gimbal_mm 必须为二维有限坐标。');
dx = targetYX(1) - center(1);
dy = targetYX(2) - center(2);
if dx == 0 && dy == 0
    bearing_deg = 0;
else
    bearing_deg = atan2d(dx, dy);
end
end
