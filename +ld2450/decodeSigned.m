function value = decodeSigned(raw)
%DECODESIGNED 将 LD2450 的原始 uint16 解码为有符号整数（不是普通补码）。
%   raw >= 0x8000 -> +(raw-0x8000)；raw < 0x8000 -> -(raw)。
raw = double(raw);
assert(all(isfinite(raw(:))) && all(raw(:) == round(raw(:))) && ...
    all(raw(:) >= 0 & raw(:) <= 65535), 'ld2450:OutOfRange', ...
    '原始值必须在 [0,65535] 整数范围内。');
value = zeros(size(raw));
pos = raw >= 32768;
value(pos) = raw(pos) - 32768;
value(~pos) = -raw(~pos);
end
