function crc = crc16ccitt(bytes)
%CRC16CCITT CRC-16/CCITT-FALSE：poly=0x1021, init=0xFFFF, no final xor。
%   输入：字节数组（0..255），可为 char/uint8/double 行/列。
%   标准校验向量：ASCII "123456789" -> 0x29B1。
assert(isnumeric(bytes) || ischar(bytes), 'gimbal:InvalidBytes', '输入须为字节数组。');
if ischar(bytes), bytes = uint8(bytes); end
b = double(bytes(:).');
assert(all(isfinite(b)) && all(b == round(b)) && all(b >= 0 & b <= 255), ...
    'gimbal:InvalidBytes', '字节值须在0..255。');
crc = uint16(hex2dec('FFFF'));
poly = uint16(hex2dec('1021'));
for k = 1:numel(b)
    crc = bitxor(crc, bitshift(uint16(b(k)),8));
    for bit = 1:8
        if bitand(crc, uint16(hex2dec('8000'))) ~= 0
            crc = bitxor(bitshift(crc,1), poly);
        else
            crc = bitshift(crc,1);
        end
    end
end
end
