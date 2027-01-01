function G = defaultConfig()
%DEFAULTCONFIG 270° 水平（Y 平面）云台舵机模型与上下位机协议参数。
%   轴承角 bearing：0°=全局+Y/正前，正=向右（全局+X）。
%   舵机行程：0..270°；默认中位135°对应 bearing=0°，正方向同向。
%   PWM 500..2500 us 是常见270°舵机标称，实物必须先标定端点/中位/方向。
G = struct();
G.axis = 'Y-plane horizontal pan (yaw around vertical axis)';
G.servoTravel_deg = 270;
G.centerTravel_deg = 135;
G.bearingRange_deg = [-135 135];  % 270° 行程相对正前方可覆盖的方位范围
G.direction = +1;                % +1: 舵机行程增大 -> 镜头方位向右增大
G.pwmMin_us = 500;
G.pwmMax_us = 2500;
G.maxRate_deg_s = 180;           % 软件限速，防止镜头/机构冲击
G.initialTravel_deg = 135;
G.positionDeadband_deg = 0.15;    % 仅影响是否标记微动，不改变映射测试
G.lookahead_s = 0.18;            % 预测提前量，供跟踪器瞄准预测位置
G.ttl_ms = 350;                  % 下位机看门狗：约3.5帧@10Hz仍有效
G.uartBaud = 115200;
G.uartFormat = '8N1';
G.protocolVersion = 1;
G.sof = uint8([hex2dec('A5'), hex2dec('5A')]);
G.cmdPanSet = uint8(hex2dec('01'));
G.cmdDisable = uint8(hex2dec('02'));
G.cmdAck = uint8(hex2dec('81'));
G.payloadMax = 64;
G.crc = 'CRC-16/CCITT-FALSE poly=0x1021 init=0xFFFF no final xor';
assert(G.servoTravel_deg > 0 && numel(G.bearingRange_deg)==2 && ...
    G.bearingRange_deg(1) < G.bearingRange_deg(2), ...
    'gimbal:InvalidConfig','servoTravel_deg/bearingRange_deg 配置无效。');
assert(any(G.direction == [-1 1]), 'gimbal:InvalidConfig','direction 只能为 ±1。');
end
