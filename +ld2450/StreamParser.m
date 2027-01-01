classdef StreamParser < handle
%STREAMPARSER LD2450 原始字节流的增量帧解析/重同步器。
%   用法：
%       parser = ld2450.StreamParser();
%       frames = parser.push(chunkBytes); % chunkBytes 可为任意分段、多帧、夹杂垃圾
%   - 在滚动缓冲区中搜索 AA FF 03 00；不足30字节时保留；
%   - 帧尾必须为55 CC，否则丢1字节重新同步并计入InvalidFrames/Resyncs；
%   - 官方上报帧无CRC/校验和，该解析器只校验帧头/帧尾/槽全零语义；
%   - 完整帧解码用 ld2450.decodeReportFrame，协议常量见 ld2450.constants。
    properties (Constant, Access=private)
        Header = uint8([170 255 3 0]);
        Footer = uint8([85 204]);
        FrameBytes = 30;
    end
    properties (Access=private)
        buffer = uint8([]);
    end
    properties (SetAccess=private)
        FramesDecoded = 0;
        BytesDiscarded = 0;
        InvalidFrames = 0;
        Resyncs = 0;
        BufferedBytes = 0;
    end
    methods
        function frames = push(obj, bytes)
            frames = struct('valid',{},'targetCount',{},'targets',{},'slots',{});
            if isempty(bytes)
                obj.BufferedBytes = numel(obj.buffer);
                return;
            end
            assert(isnumeric(bytes) && isreal(bytes) && all(isfinite(bytes(:))) && ...
                all(bytes(:) == round(bytes(:))) && all(bytes(:)>=0 & bytes(:)<=255), ...
                'ld2450:InvalidBytes', '串口字节必须是 0..255 的整数。');
            obj.buffer = [obj.buffer, uint8(bytes(:).')];
            while true
                buf = obj.buffer;
                idx = findHeader(buf, obj.Header);
                if isempty(idx)
                    % 保留可能是下一帧帧头前缀的最长后缀。
                    keep = 0;
                    for kk = min(3,numel(buf)):-1:1
                        if isequal(buf(end-kk+1:end), obj.Header(1:kk))
                            keep = kk;
                            break;
                        end
                    end
                    drop = numel(buf) - keep;
                    if drop > 0
                        obj.BytesDiscarded = obj.BytesDiscarded + drop;
                        obj.buffer = buf(drop+1:end);
                    end
                    break;
                end
                if idx > 1
                    obj.BytesDiscarded = obj.BytesDiscarded + idx - 1;
                    buf = buf(idx:end);
                    obj.buffer = buf;
                end
                if numel(buf) < obj.FrameBytes
                    break;
                end
                candidate = buf(1:obj.FrameBytes);
                if isequal(candidate(29:30), obj.Footer)
                    frames(end+1) = ld2450.decodeReportFrame(candidate); %#ok<AGROW>
                    obj.FramesDecoded = obj.FramesDecoded + 1;
                    obj.buffer = buf(31:end);
                else
                    % 帧头后的内容不足一帧或帧尾错误：丢1字节重新找帧头。
                    obj.InvalidFrames = obj.InvalidFrames + 1;
                    obj.Resyncs = obj.Resyncs + 1;
                    obj.BytesDiscarded = obj.BytesDiscarded + 1;
                    obj.buffer = buf(2:end);
                end
            end
            obj.BufferedBytes = numel(obj.buffer);
        end

        function reset(obj)
            obj.buffer = uint8([]);
            obj.FramesDecoded = 0;
            obj.BytesDiscarded = 0;
            obj.InvalidFrames = 0;
            obj.Resyncs = 0;
            obj.BufferedBytes = 0;
        end
    end
end

function idx = findHeader(buf, header)
idx = [];
for i = 1:(numel(buf)-3)
    if isequal(buf(i:i+3), header)
        idx = i;
        return;
    end
end
end
