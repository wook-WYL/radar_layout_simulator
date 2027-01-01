function cmd = decodePanCommand(frameBytes)
%DECODEPANCOMMAND 解析/校验 SET_PAN 命令帧（MCU 端参考解析）。
G = gimbal.defaultConfig();
f = gimbal.decodeFrame(frameBytes);
assert(f.type == G.cmdPanSet, 'gimbal:WrongType','期望 SET_PAN(0x01)，收到0x%02X。', f.type);
assert(f.payloadLength == 6, 'gimbal:InvalidFrame','SET_PAN 载荷长度应为6。');
p = f.payload;
angle = double(p(1)) + 256*double(p(2));
flags = p(3);
ttl = double(p(4)) + 256*double(p(5));
assert(angle <= 27000, 'gimbal:InvalidAngle','舵机行程命令超出0..27000（0..270.00°）：%d。', angle);
assert(p(6) == 0, 'gimbal:InvalidFrame','reserved 必须为0。');
cmd = struct('seq',f.seq,'angle_cdeg',angle,'servoTravel_deg',angle/100, ...
    'flags',flags,'enable',logical(bitand(flags,uint8(1))), ...
    'ttl_ms',ttl,'reserved',p(6),'crc16',f.crc16);
end
