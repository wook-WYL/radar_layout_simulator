function ack = decodeAckFrame(frameBytes)
%DECODEACKFRAME 解析 ACK(0x81) 帧。
G = gimbal.defaultConfig();
f = gimbal.decodeFrame(frameBytes);
assert(f.type == G.cmdAck, 'gimbal:WrongType','期望 ACK(0x81)，收到0x%02X。', f.type);
assert(f.payloadLength == 4, 'gimbal:InvalidFrame','ACK 载荷长度应为4。');
p = f.payload;
angle = double(p(3)) + 256*double(p(4));
ack = struct('seq',f.seq,'ackedType',p(1),'status',p(2),'ok',p(2)==0, ...
    'appliedAngleCdeg',angle,'appliedTravel_deg',angle/100,'crc16',f.crc16);
end
