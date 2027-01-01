function result = decodeReportFrame(frame)
%DECODEREPORTFRAME 解码 30 字节 LD2450 官方上报帧。
%   返回：valid、targetCount、targets（仅存在的目标 struct 数组）、
%   slots（三槽的 present/x_mm/y_mm/speed_cm_s/distance_resolution_mm）。
%   非结构化校验失败会抛错；流式解析请使用 ld2450.StreamParser。
C = ld2450.constants();
assert(isnumeric(frame) && numel(frame) == C.frameBytes && ...
    all(isfinite(frame(:))) && all(frame(:) == round(frame(:))) && ...
    all(frame(:) >= 0 & frame(:) <= 255), 'ld2450:InvalidFrame', ...
    '上报帧必须是30个字节值。');
frame = uint8(frame(:).');
assert(isequal(frame(1:4), C.header), 'ld2450:InvalidFrame', '上报帧头应为 AA FF 03 00。');
assert(isequal(frame(29:30), C.footer), 'ld2450:InvalidFrame', '上报帧尾应为 55 CC。');

targets = struct('x_mm',{},'y_mm',{},'speed_cm_s',{},'distance_resolution_mm',{});
slots = repmat(struct('present',false,'x_mm',NaN,'y_mm',NaN, ...
    'speed_cm_s',NaN,'distance_resolution_mm',NaN), 1, C.maxTargets);
for k = 1:C.maxTargets
    idx = 4 + (k-1)*C.targetBlockBytes + (1:C.targetBlockBytes);
    [t, p] = ld2450.decodeTargetBlock(frame(idx));
    slots(k).present = p;
    if p
        slots(k).x_mm = t.x_mm;
        slots(k).y_mm = t.y_mm;
        slots(k).speed_cm_s = t.speed_cm_s;
        slots(k).distance_resolution_mm = t.distance_resolution_mm;
        targets(end+1) = t; %#ok<AGROW>
    end
end
result = struct('valid',true,'targetCount',numel(targets), ...
    'targets',targets,'slots',slots);
end
