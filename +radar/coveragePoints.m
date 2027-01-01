function [inside, range_mm, angle_deg, localX, localY] = coveragePoints(X, Y, pose, P)
%COVERAGEPOINTS 对全局点阵列统一执行 2D 环形扇形探测判定。
%   探测原点 O 为 poseToGeometry 的前端面中心；先把全局点反旋转到局部：
%       [qx;qy] = R'*([X;Y]-O)
%       range = hypot(qx,qy); angle = atan2d(qx,qy)  % 0°=正前方，右正左负
%   只有 minRange <= range <= maxRange 且 |angle| <= fov/2 才探测到。
%   边界带 1e-9 数值容差；其余点严格按该共同定义。
assert(isnumeric(X) && isnumeric(Y), 'radar:InvalidPoints', 'X/Y 必须为数值阵列。');
assert(isequal(size(X), size(Y)), 'radar:InvalidPoints', 'X/Y 尺寸必须相同。');
assert(all(isfinite(X(:))) && all(isfinite(Y(:))), 'radar:InvalidPoints', 'X/Y 不得含 NaN/Inf。');
radar.validateParams(P);
G = radar.poseToGeometry(pose, P);

dx = X - G.origin_mm(1);
dy = Y - G.origin_mm(2);
% q = R.'*[dx;dy]；R=[c s;-s c]，所以 R.'=[c -s;s c]。
c = G.R(1,1);
s = G.R(1,2);
localX =  c*dx - s*dy;
localY =  s*dx + c*dy;
range_mm = hypot(localX, localY);
angle_deg = atan2d(localX, localY);

tolR = 1e-9 * max(1, P.maxRange_mm);
tolA = 1e-9;
inside = range_mm >= (P.minRange_mm - tolR) & range_mm <= (P.maxRange_mm + tolR) & ...
         abs(angle_deg) <= (P.fov_deg/2 + tolA);
end
