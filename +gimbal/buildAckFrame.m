function frame = buildAckFrame(seq, ackedType, statusCode, angle_cdeg)
%BUILDACKFRAME 构造 MCU->上位机 ACK(0x81)，载荷4字节。
%   payload: acked_type(u8) | status(u8,0=成功) | applied_angle_cdeg(u16 LE)
G = gimbal.defaultConfig();
assert(isnumeric(ackedType) && isscalar(ackedType) && ackedType==round(ackedType) && ...
    ackedType>=0 && ackedType<=255, 'gimbal:InvalidAck','ackedType 无效。');
assert(isnumeric(statusCode) && isscalar(statusCode) && statusCode==round(statusCode) && ...
    statusCode>=0 && statusCode<=255, 'gimbal:InvalidAck','statusCode 无效。');
assert(isnumeric(angle_cdeg) && isscalar(angle_cdeg) && isfinite(angle_cdeg) && ...
    angle_cdeg==round(angle_cdeg) && angle_cdeg>=0 && angle_cdeg<=27000, ...
    'gimbal:InvalidAck','applied_angle_cdeg 无效。');
if nargin < 2 || isempty(ackedType), ackedType = G.cmdPanSet; end
if nargin < 3 || isempty(statusCode), statusCode = 0; end
if nargin < 4 || isempty(angle_cdeg), angle_cdeg = 0; end
a = double(angle_cdeg);
payload = uint8([ackedType, statusCode, mod(a,256), floor(a/256)]);
frame = gimbal.encodeFrame(G.cmdAck, seq, payload);
end
