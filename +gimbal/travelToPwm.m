function pwm_us = travelToPwm(travel_deg, G)
%TRAVELTOPWM 舵机行程(0..270°) -> 理论PWM脉宽(us)，默认500..2500us。
%   额定值须按实物标定；返回值不强制取整，协议发送时应 round。
if nargin < 2 || isempty(G), G = gimbal.defaultConfig(); end
assert(isnumeric(travel_deg) && all(isfinite(travel_deg(:))) && ...
    all(travel_deg(:)>=0 & travel_deg(:)<=G.servoTravel_deg), ...
    'gimbal:InvalidTravel','舵机行程必须在0..270°内。');
pwm_us = G.pwmMin_us + (double(travel_deg)/G.servoTravel_deg) * (G.pwmMax_us-G.pwmMin_us);
end
