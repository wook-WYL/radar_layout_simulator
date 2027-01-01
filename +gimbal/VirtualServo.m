classdef VirtualServo < handle
%VIRTUALSERVO 无硬件时模拟270°云台下位机：解码命令、更新行程并回ACK。
%   仅模拟协议/行程语义，不模拟舵机动力学（限速已由controllerStep完成）。
    properties
        Config
        Travel_deg
        Enabled = true
        LastSeq = -1
        CommandsAccepted = 0
        StopReceived = 0
        CrcErrors = 0
        LastAck = uint8([])
    end
    methods
        function obj = VirtualServo(cfg)
            if nargin < 1 || isempty(cfg), cfg = gimbal.defaultConfig(); end
            obj.Config = cfg;
            obj.Travel_deg = cfg.centerTravel_deg;
        end

        function ack = applyFrame(obj, frameBytes)
            f = gimbal.decodeFrame(frameBytes);
            G = obj.Config;
            switch f.type
                case G.cmdPanSet
                    c = gimbal.decodePanCommand(frameBytes);
                    obj.Travel_deg = c.servoTravel_deg;
                    obj.Enabled = c.enable;
                    obj.LastSeq = f.seq;
                    obj.CommandsAccepted = obj.CommandsAccepted + 1;
                    ack = gimbal.buildAckFrame(f.seq,G.cmdPanSet,0,c.angle_cdeg);
                case G.cmdDisable
                    obj.Enabled = false;
                    obj.LastSeq = f.seq;
                    obj.StopReceived = obj.StopReceived + 1;
                    ack = gimbal.buildAckFrame(f.seq,G.cmdDisable,0,round(obj.Travel_deg*100));
                otherwise
                    ack = gimbal.buildAckFrame(f.seq,f.type,1,round(obj.Travel_deg*100));
                    error('gimbal:UnsupportedCommand','不支持的命令类型0x%02X。',f.type);
            end
            obj.LastAck = ack;
        end
    end
end
