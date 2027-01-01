function frame = buildPanFrame(angle_cdeg, ttl_ms, enable, seq)
%BUILDPANFRAME 构造 SET_PAN(0x01) 固定载荷6字节命令帧。
%   payload: angle_cdeg(u16 LE, 0..27000) | flags(u8, bit0=enable) |
%            ttl_ms(u16 LE) | reserved(u8=0)
G = gimbal.defaultConfig();
assert(isnumeric(angle_cdeg) && isscalar(angle_cdeg) && isfinite(angle_cdeg) && ...
    angle_cdeg == round(angle_cdeg) && angle_cdeg >= 0 && angle_cdeg <= 27000, ...
    'gimbal:InvalidAngle','angle_cdeg 必须为0..27000的整数（0.01°单位）。');
assert(isnumeric(ttl_ms) && isscalar(ttl_ms) && isfinite(ttl_ms) && ...
    ttl_ms == round(ttl_ms) && ttl_ms >= 0 && ttl_ms <= 65535, ...
    'gimbal:InvalidTtl','ttl_ms 必须为0..65535整数。');
if nargin < 3 || isempty(enable), enable = true; end
if nargin < 4 || isempty(seq), seq = 0; end
flags = uint8(logical(enable));
payload = uint8([u16le(angle_cdeg), flags, u16le(ttl_ms), uint8(0)]);
frame = gimbal.encodeFrame(G.cmdPanSet, seq, payload);
end

function b = u16le(v)
v = double(v);
b = uint8([mod(v,256), floor(v/256)]);
end
