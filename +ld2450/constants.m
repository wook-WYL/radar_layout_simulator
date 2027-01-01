function C = constants()
%CONSTANTS HLK-LD2450 官方串口通信协议 V1.03 上报数据常量（原始字节）。
% 帧：AA FF 03 00 + 目标1/2/3 各8字节 + 55 CC，共30字节，无校验和。
C = struct();
C.protocolVersion = 'HLK-LD2450 串口通信协议 V1.03 (2023-10-17)';
C.header = uint8([hex2dec('AA'), hex2dec('FF'), hex2dec('03'), hex2dec('00')]);
C.footer = uint8([hex2dec('55'), hex2dec('CC')]);
C.frameBytes = 30;
C.targetBlockBytes = 8;
C.maxTargets = 3;
C.headerBytes = 4;
C.footerBytes = 2;
C.baud = 256000;
C.dataBits = 8;
C.stopBits = 1;
C.parity = 'none';
C.reportRateHz = 10;
C.coordinateUnit = 'mm';
C.speedUnit = 'cm/s';
C.resolutionUnit = 'mm';
C.encoding = 'signed int16-style sign-bit: bit15=1 -> +(raw-32768), bit15=0 -> -raw';
C.absentTarget = 'all 8 bytes zero';
C.crc = 'none (only header/slot framing/zero-slot convention)';
end
