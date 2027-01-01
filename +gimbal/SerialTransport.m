classdef SerialTransport < handle
%SERIALTRANSPORT 可选物理串口发送（基础 MATLAB serialport），带防锁死握手与回环模式。
%   默认仅上位机→MCU写；每次send会尽力非阻塞读取串口已有字节，避免ACK堆积。
%   loopback=true 时完全不打开系统串口，只把发出的帧记录到 LoopbackFrames，用于
%   自动测试发送路径/字节数；GUI 默认不启用物理串口，因此无硬件也能运行。
%   v4.2（参考CASE_2026-11-15_MATLAB_IMU_DEBUGGER.md）：
%   MATLAB serialport 构造/打开时会把 DTR/RTS 置高；若板上 DTR→NRST、RTS→BOOT0，
%   会复位/把MCU锁在BOOT。真实打开后立即按 **先DTR false、后RTS false** 释放，
%   随后flush清启动噪声、等待BootDelay_s（默认1.5s）给固件启动、再flush，最后才
%   允许发送。顺序和等待均可配置（ReleaseDTR/ReleaseRTS/BootDelay_s），不会设置
%   Terminator（协议为定长二进制帧）。实际物理串口链路仍需上板验证。
    properties (SetAccess=private)
        PortName
        Baud
        Port = []
        IsOpen = false
        Loopback = false
        BytesSent = 0
        FramesSent = 0
        RxBytesReceived = 0
        LastSeq = NaN
        LastError = ''
        LoopbackFrames = {}
        % ---- v4.2 防锁死握手状态 ----------------------------------------
        ReleaseDTR = true
        ReleaseRTS = true
        BootDelay_s = 1.5
        DTRReleased = false
        RTSReleased = false
        HandshakeWarning = ''
        OpenTrace = {}
    end
    methods
        function obj = SerialTransport(portName,baud,loopback,opts)
            if nargin < 1 || isempty(portName), portName = 'COM3'; end
            if nargin < 2 || isempty(baud), baud = 115200; end
            if nargin < 3 || isempty(loopback), loopback = false; end
            assert(ischar(portName) || isstring(portName), 'gimbal:InvalidPort', ...
                'PortName 必须为字符串。');
            assert(isnumeric(baud) && isscalar(baud) && isfinite(baud) && baud > 0, ...
                'gimbal:InvalidBaud', 'Baud 必须为正有限标量。');
            obj.PortName = char(portName);
            obj.Baud = double(baud);
            obj.Loopback = logical(loopback);
            if nargin >= 4 && ~isempty(opts)
                assert(isstruct(opts),'gimbal:InvalidOptions','握手选项须为struct。');
                if isfield(opts,'releaseDTR') && ~isempty(opts.releaseDTR)
                    obj.ReleaseDTR = logical(opts.releaseDTR);
                end
                if isfield(opts,'releaseRTS') && ~isempty(opts.releaseRTS)
                    obj.ReleaseRTS = logical(opts.releaseRTS);
                end
                if isfield(opts,'bootDelay_s') && ~isempty(opts.bootDelay_s)
                    assert(isnumeric(opts.bootDelay_s) && isscalar(opts.bootDelay_s) && ...
                        isfinite(opts.bootDelay_s) && opts.bootDelay_s >= 0 && opts.bootDelay_s <= 10, ...
                        'gimbal:InvalidBootDelay','bootDelay_s 必须在0..10秒。');
                    obj.BootDelay_s = double(opts.bootDelay_s);
                end
            end
        end

        function seq = getOpenSequence(obj)
            % 返回真实打开后将执行的防锁死顺序，供界面显示/无硬件测试核对。
            if obj.Loopback
                seq = {'loopback: no hardware open, no DTR/RTS/pause'};
                return;
            end
            seq = {};
            if obj.ReleaseDTR, seq{end+1} = 'setDTR(false)'; end
            if obj.ReleaseRTS, seq{end+1} = 'setRTS(false)'; end
            seq{end+1} = 'flush(startup)';
            if obj.BootDelay_s > 0
                seq{end+1} = sprintf('pause(%.3f)',obj.BootDelay_s);
                seq{end+1} = 'flush(after-boot)';
            end
        end

        function open(obj)
            if obj.IsOpen, return; end
            obj.OpenTrace = {};
            obj.DTRReleased = false;
            obj.RTSReleased = false;
            obj.HandshakeWarning = '';
            if obj.Loopback
                obj.IsOpen = true;
                obj.LastError = '';
                obj.OpenTrace = {'loopback: no hardware open'};
                return;
            end
            assert(exist('serialport','file') == 2 || exist('serialport','builtin') == 5, ...
                'gimbal:NoSerialSupport', '当前 MATLAB 没有基础 serialport 支持。');
            try
                % serialport构造时即打开端口；不设置Terminator（定长二进制协议）。
                obj.Port = serialport(obj.PortName,obj.Baud,'DataBits',8, ...
                    'StopBits',1,'Parity','none','FlowControl','none','Timeout',0.05);
                obj.OpenTrace{end+1} = 'serialport opened';
                % ---- 关键顺序：先释放DTR(NRST)，再释放RTS(BOOT0)，不要反过来 ----
                if obj.ReleaseDTR
                    try
                        setDTR(obj.Port,false);
                        obj.DTRReleased = true;
                        obj.OpenTrace{end+1} = 'setDTR(false)';
                    catch ME
                        obj.HandshakeWarning = ['setDTR(false)失败：' ME.message];
                        obj.OpenTrace{end+1} = ['setDTR failed: ' ME.message];
                    end
                end
                if obj.ReleaseRTS
                    try
                        setRTS(obj.Port,false);
                        obj.RTSReleased = true;
                        obj.OpenTrace{end+1} = 'setRTS(false)';
                    catch ME
                        if isempty(obj.HandshakeWarning), sep = ''; else, sep = ' | '; end
                        obj.HandshakeWarning = [obj.HandshakeWarning sep 'setRTS(false)失败：' ME.message];
                        obj.OpenTrace{end+1} = ['setRTS failed: ' ME.message];
                    end
                end
                % 清启动噪声；给固件1.5s启动/枚举稳定后再清一次，之后才允许首帧发送。
                try, flush(obj.Port); obj.OpenTrace{end+1} = 'flush(startup)'; catch, end
                if obj.BootDelay_s > 0
                    pause(obj.BootDelay_s);
                    obj.OpenTrace{end+1} = sprintf('pause(%.3f)',obj.BootDelay_s);
                    try, flush(obj.Port); obj.OpenTrace{end+1} = 'flush(after-boot)'; catch, end
                end
                obj.IsOpen = true;
                obj.LastError = '';
            catch ME
                try
                    if ~isempty(obj.Port), delete(obj.Port); end
                catch
                end
                obj.Port = [];
                obj.IsOpen = false;
                obj.LastError = ME.message;
                rethrow(ME);
            end
        end

        function send(obj,frameBytes,seq)
            if nargin < 3, seq = NaN; end
            assert(obj.IsOpen, 'gimbal:PortNotOpen','串口尚未打开（先调用open）。');
            assert(isnumeric(frameBytes) && ~isempty(frameBytes) && ...
                all(isfinite(frameBytes(:))) && all(frameBytes(:)==round(frameBytes(:))) && ...
                all(frameBytes(:)>=0 & frameBytes(:)<=255), ...
                'gimbal:InvalidFrame','发送数据须为非空字节数组。');
            bytes = uint8(frameBytes(:).');
            if obj.Loopback
                obj.LoopbackFrames{end+1} = bytes;
                obj.FramesSent = obj.FramesSent + 1;
                obj.BytesSent = obj.BytesSent + numel(bytes);
                obj.LastSeq = seq;
                obj.LastError = '';
                return;
            end
            try
                write(obj.Port,bytes,'uint8');
                obj.FramesSent = obj.FramesSent + 1;
                obj.BytesSent = obj.BytesSent + numel(bytes);
                obj.LastSeq = seq;
                obj.LastError = '';
                % 非阻塞尽力读取下位机ACK/遥测，防止串口输入缓冲累积。
                try
                    n = obj.Port.NumBytesAvailable;
                    if n > 0
                        data = read(obj.Port,n,'uint8');
                        obj.RxBytesReceived = obj.RxBytesReceived + numel(data);
                    end
                catch
                end
            catch ME
                obj.LastError = ME.message;
                rethrow(ME);
            end
        end

        function close(obj)
            try
                if ~obj.Loopback && ~isempty(obj.Port)
                    try, delete(obj.Port); catch, end
                end
            catch
            end
            obj.Port = [];
            obj.IsOpen = false;
        end

        function delete(obj)
            try, obj.close(); catch, end
        end
    end
end
