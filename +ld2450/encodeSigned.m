function raw = encodeSigned(value)
%ENCODESIGNED 将 LD2450 的 15 位幅值+符号位格式编码为 uint16 原始值。
%   官方：最高位=1 表示正，数值=raw-32768；最高位=0 表示负，数值=-raw。
%   允许范围 [-32767, 32767]；0 编码为 0x8000（正零），与全零缺失槽不同。
v = double(value);
assert(all(isfinite(v(:))) && all(v(:) == round(v(:))) && ...
    all(v(:) >= -32767 & v(:) <= 32767), 'ld2450:OutOfRange', ...
    'LD2450 signed 值必须是 [-32767,32767] 内的整数。');
raw = zeros(size(v), 'uint16');
pos = v >= 0;
raw(pos) = uint16(32768 + v(pos));
raw(~pos) = uint16(-v(~pos));
end
