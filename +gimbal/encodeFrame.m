function frame = encodeFrame(type, seq, payload)
%ENCODEFRAME 构造上下位机云台控制协议帧。
%   帧：A5 5A | VER(1) | TYPE(1) | SEQ(2 LE) | LEN(2 LE) | PAYLOAD(LEN) | CRC16(2 LE)
%   CRC 覆盖 VER..PAYLOAD 末字节（不含SOF、不含CRC本身）。
G = gimbal.defaultConfig();
if nargin < 3 || isempty(payload), payload = zeros(1,0,'uint8'); end
assert(isnumeric(type) && isscalar(type) && isfinite(type) && type==round(type) && type>=0 && type<=255, ...
    'gimbal:InvalidFrame','type 必须为 0..255 整数。');
assert(isnumeric(seq) && isscalar(seq) && isfinite(seq) && seq==round(seq) && seq>=0 && seq<=65535, ...
    'gimbal:InvalidFrame','seq 必须为 0..65535 整数。');
assert(isnumeric(payload) && all(isfinite(payload(:))) && ...
    all(payload(:)==round(payload(:))) && all(payload(:)>=0 & payload(:)<=255), ...
    'gimbal:InvalidFrame','payload 必须为字节数组。');
payload = uint8(payload(:).');
assert(numel(payload) <= G.payloadMax, 'gimbal:InvalidFrame','payload 超过64字节上限。');
len = numel(payload);
body = [G.protocolVersion, uint8(type), u16le(seq), u16le(len), payload];
crc = gimbal.crc16ccitt(body);
frame = uint8([G.sof, body, u16le(double(crc))]);
end

function b = u16le(v)
v = double(v);
b = uint8([mod(v,256), floor(v/256)]);
end
