function [target, present] = decodeTargetBlock(block)
%DECODETARGETBLOCK 解码 8 字节目标槽；全零槽表示目标不存在。
assert(isnumeric(block) && numel(block) == 8 && ...
    all(isfinite(block(:))) && all(block(:) == round(block(:))) && ...
    all(block(:) >= 0 & block(:) <= 255), 'ld2450:InvalidFrame', ...
    '目标槽必须是 8 个字节值。');
block = uint8(block(:).');
if all(block == 0)
    target = [];
    present = false;
    return;
end
xRaw = u16(block(1:2));
yRaw = u16(block(3:4));
speedRaw = u16(block(5:6));
resRaw = u16(block(7:8));
target = struct();
target.x_mm = ld2450.decodeSigned(xRaw);
target.y_mm = ld2450.decodeSigned(yRaw);
target.speed_cm_s = ld2450.decodeSigned(speedRaw);
target.distance_resolution_mm = double(resRaw);
present = true;
end

function v = u16(b)
v = double(b(1)) + 256*double(b(2));
end
