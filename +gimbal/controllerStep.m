function [ctrl, cmd] = controllerStep(ctrl, bearing_deg, dt_s, G)
%CONTROLLERSTEP 云台水平舵机一步控制：限幅 + 限速 + PWM映射。
%   [ctrl,cmd] = gimbal.controllerStep(ctrl,bearing_deg,dt_s)
%   bearing_deg：期望镜头水平方位（左负右正，0=+Y）；NaN/Inf 表示无有效目标，
%                此时 cmd.valid=false、舵机保持上一个行程且不下发新PWM。
%   ctrl 保存上一行程/序号；第一帧从 G.initialTravel_deg=135° 中位开始，
%   以 maxRate_deg_s 限速逼近目标，避免上电/重启突跳。
if nargin < 4 || isempty(G), G = gimbal.defaultConfig(); end
assert(isnumeric(dt_s) && isscalar(dt_s) && isfinite(dt_s) && dt_s > 0, ...
    'gimbal:InvalidDt','dt_s 必须为正有限标量。');
if isempty(ctrl) || ~isstruct(ctrl) || ~isfield(ctrl,'travel_deg')
    ctrl = struct('travel_deg',G.initialTravel_deg,'initialized',false, ...
        'commandCount',0,'lastBearing_deg',NaN);
end
if ~isnumeric(bearing_deg) || ~isscalar(bearing_deg) || ~isfinite(bearing_deg)
    cmd = struct('valid',false,'reason','no_tracked_target', ...
        'sequence',mod(ctrl.commandCount,65536),'servoTravel_deg',ctrl.travel_deg, ...
        'pwm_us',round(gimbal.travelToPwm(ctrl.travel_deg,G)), ...
        'targetTravel_deg',NaN,'requestedBearing_deg',NaN,'limitedBearing_deg',NaN, ...
        'saturated',false,'rateLimited',false,'maxRate_deg_s',G.maxRate_deg_s);
    ctrl.lastBearing_deg = NaN;
    return;
end
map = gimbal.bearingToTravel(bearing_deg,G);
maxStep = G.maxRate_deg_s * dt_s;
requestedDelta = map.servoTravel_deg - ctrl.travel_deg;
delta = min(max(requestedDelta,-maxStep),maxStep);
travel = ctrl.travel_deg + delta;
rateLimited = abs(requestedDelta) > maxStep + 1e-9;
ctrl.travel_deg = travel;
ctrl.initialized = true;
ctrl.lastBearing_deg = bearing_deg;
seq = mod(ctrl.commandCount,65536);
ctrl.commandCount = ctrl.commandCount + 1;
cmd = struct('valid',true,'reason','tracking', ...
    'sequence',seq,'servoTravel_deg',travel, ...
    'pwm_us',round(gimbal.travelToPwm(travel,G)), ...
    'targetTravel_deg',map.servoTravel_deg, ...
    'requestedBearing_deg',bearing_deg,'limitedBearing_deg',map.limitedBearing_deg, ...
    'saturated',map.saturated,'rateLimited',rateLimited, ...
    'maxRate_deg_s',G.maxRate_deg_s);
end
