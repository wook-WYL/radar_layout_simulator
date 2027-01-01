function frame = encodeReportFrame(targets)
%ENCODEREPORTFRAME 编码 30 字节 LD2450 官方上报帧（无 CRC/校验和）。
%   targets：1~3 个目标 struct 数组；[] 或 {} 表示无目标；不足 3 个的槽补零。
%   布局：AA FF 03 00 | slot1(8B) slot2(8B) slot3(8B) | 55 CC。
%   目标字段：x_mm,y_mm,speed_cm_s,distance_resolution_mm；X/Y 是雷达局部坐标。
C = ld2450.constants();
if nargin < 1, targets = []; end
if isempty(targets)
    n = 0;
elseif isstruct(targets)
    n = numel(targets);
elseif iscell(targets)
    n = numel(targets);
else
    error('ld2450:InvalidTarget', 'targets 须是目标 struct 数组、cell 或空。');
end
assert(n <= C.maxTargets, 'ld2450:InvalidFrame', ...
    '标准上报帧最多包含 3 个目标；收到 %d 个。', n);
blocks = zeros(3, C.targetBlockBytes, 'uint8');
for k = 1:n
    if iscell(targets), item = targets{k}; else, item = targets(k); end
    blocks(k,:) = ld2450.encodeTargetBlock(item);
end
frame = [C.header, reshape(blocks.',1,[]), C.footer];
assert(numel(frame) == C.frameBytes, 'ld2450:Internal', '上报帧长度应为30字节。');
frame = uint8(frame);
end
