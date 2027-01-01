function block = encodeTargetBlock(target)
%ENCODETARGETBLOCK 将单个目标结构编码为 8 字节（小端）目标槽。
%   target=[] 表示该槽不存在 -> 8 个 0x00。
%   target 字段：x_mm, y_mm, speed_cm_s, distance_resolution_mm。
block = zeros(1,8,'uint8');
if isempty(target)
    return;
end
assert(isstruct(target) && isscalar(target) && ...
    all(isfield(target, {'x_mm','y_mm','speed_cm_s','distance_resolution_mm'})), ...
    'ld2450:InvalidTarget', '目标须含 x_mm/y_mm/speed_cm_s/distance_resolution_mm。');
fields = {'x_mm','y_mm','speed_cm_s','distance_resolution_mm'};
for k = 1:4
    v = target.(fields{k});
    assert(isnumeric(v) && isscalar(v) && isfinite(v), 'ld2450:InvalidTarget', ...
        '%s 必须为有限标量。', fields{k});
end
x = round(target.x_mm);
y = round(target.y_mm);
speed = round(target.speed_cm_s);
res = round(target.distance_resolution_mm);
assert(res >= 0 && res <= 65535, 'ld2450:OutOfRange', ...
    'distance_resolution_mm 必须在 [0,65535] 内。');
raw = [ld2450.encodeSigned(x), ld2450.encodeSigned(y), ...
       ld2450.encodeSigned(speed), uint16(res)];
block(1:2) = u16le(raw(1));
block(3:4) = u16le(raw(2));
block(5:6) = u16le(raw(3));
block(7:8) = u16le(raw(4));
end

function b = u16le(v)
b = uint8([mod(double(v),256), floor(double(v)/256)]);
end
