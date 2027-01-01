function map = bearingToTravel(bearing_deg, G)
%BEARINGTOTRAVEL 水平方位角 -> 270° 舵机行程（deg），含范围限幅。
%   bearing=0（+Y正前） 对应中位 centerTravel=135°。
%   G.direction=+1 时，bearing 增大（向右） -> 行程增大；=-1 时反向。
%   270° 行程只能覆盖 [-135°,+135°] 的水平方位；目标在身后时饱和。
if nargin < 2 || isempty(G), G = gimbal.defaultConfig(); end
assert(isnumeric(bearing_deg) && isscalar(bearing_deg) && isfinite(bearing_deg), ...
    'gimbal:InvalidBearing','bearing_deg 必须为有限标量。');
limited = min(max(bearing_deg, G.bearingRange_deg(1)), G.bearingRange_deg(2));
travel = G.centerTravel_deg + G.direction * limited;
travel = min(max(travel, 0), G.servoTravel_deg);
map = struct();
map.requestedBearing_deg = bearing_deg;
map.limitedBearing_deg = limited;
map.saturated = abs(limited - bearing_deg) > 1e-9;
map.servoTravel_deg = travel;
map.servoAngle_deg = travel; % 同义，兼容舵机角命名
map.direction = G.direction;
end
