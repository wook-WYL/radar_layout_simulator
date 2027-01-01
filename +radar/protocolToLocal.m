function localPoint = protocolToLocal(rawPoint, P)
%PROTOCOLTOLOCAL 将 LD2450 上报的 X/Y 读数适配为规范局部坐标（mm）。
%   仅做软件边界的符号标定，不解析串口字节流。
%   默认协议：X 正值=面向正前方时右侧，Y 正值=前方，与模型局部系一致。
wasColumn = size(rawPoint,2) == 1 && numel(rawPoint) == 2;
assert(wasColumn || (isnumeric(rawPoint) && size(rawPoint,2) == 2), ...
    'radar:InvalidPoint', 'rawPoint 须为 2x1 或 Nx2 数值矩阵。');
assert(all(isfinite(rawPoint(:))), 'radar:InvalidPoint', 'rawPoint 不得含 NaN/Inf。');
assert(isfield(P,'protocol') && isstruct(P.protocol), 'radar:InvalidParams', ...
    '缺少 protocol 标定字段。');
assert(any(P.protocol.xSign == [1 -1]) && any(P.protocol.ySign == [1 -1]), ...
    'radar:InvalidProtocol', 'xSign/ySign 只能为 +1 或 -1。');

sx = P.protocol.xSign;
sy = P.protocol.ySign;
if wasColumn
    localPoint = [sx*rawPoint(1); sy*rawPoint(2)];
else
    localPoint = rawPoint;
    localPoint(:,1) = sx * localPoint(:,1);
    localPoint(:,2) = sy * localPoint(:,2);
end
end
