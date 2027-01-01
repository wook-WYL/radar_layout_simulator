function s = hexString(bytes)
%HEXSTRING 字节数组转为大写空格分隔十六进制，如 'A5 5A 01 ...'。
assert(isnumeric(bytes), 'gimbal:InvalidBytes', '输入须为字节数组。');
s = strtrim(sprintf('%02X ', uint8(bytes(:).')));
end
