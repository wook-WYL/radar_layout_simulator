function frame = decodeFrame(bytes)
%DECODEFRAME 校验并解析完整的一帧上下位机云台协议。
%   对包头、版本、长度、CRC16 和尾随多余字节均严格校验；失败抛错。
G = gimbal.defaultConfig();
assert(isnumeric(bytes) && all(isfinite(bytes(:))) && ...
    all(bytes(:)==round(bytes(:))) && all(bytes(:)>=0 & bytes(:)<=255), ...
    'gimbal:InvalidFrame','输入须为字节数组。');
b = uint8(bytes(:).');
assert(numel(b) >= 10, 'gimbal:InvalidFrame','帧过短（至少10字节）。');
assert(isequal(b(1:2), G.sof), 'gimbal:InvalidFrame','SOF 应为 A5 5A。');
assert(b(3) == G.protocolVersion, 'gimbal:UnsupportedVersion', ...
    '协议版本不支持：%d。', b(3));
type = b(4);
seq = double(b(5)) + 256*double(b(6));
len = double(b(7)) + 256*double(b(8));
assert(len <= G.payloadMax, 'gimbal:InvalidFrame','LEN 超过64字节上限。');
total = 10 + len;
assert(numel(b) == total, 'gimbal:InvalidFrame', ...
    '帧长度不符：LEN=%d 期望总长%d，实际%d。', len, total, numel(b));
payload = b(9:8+len);
receivedCrc = double(b(end-1)) + 256*double(b(end));
calcCrc = double(gimbal.crc16ccitt(b(3:8+len)));
assert(receivedCrc == calcCrc, 'gimbal:BadCrc', ...
    'CRC16 不匹配：帧内0x%04X，计算0x%04X。', receivedCrc, calcCrc);
frame = struct('version',b(3),'type',type,'seq',seq,'payloadLength',len, ...
    'payload',payload,'crc16',uint16(calcCrc));
end
