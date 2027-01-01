function files = exportLog(result, outDir)
%EXPORTLOG 导出跟踪/串口协议闭环仿真日志（CSV + 逐帧HEX文本）。
if nargin < 2 || isempty(outDir)
    outDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'output');
end
if ~exist(outDir,'dir'), mkdir(outDir); end
csvPath = fullfile(outDir,'tracking_serial_log.csv');
hexPath = fullfile(outDir,'tracking_serial_commands.hex.txt');
fid = fopen(csvPath,'w','n','UTF-8');
assert(fid >= 0, 'track:ExportFailed','无法写入 %s',csvPath);
cleanupCsv = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,['step,time_s,path_seed,true_x_mm,true_y_mm,true_vx_mm_s,true_vy_mm_s,' ...
    'detected1,detected2,status,est_x_mm,est_y_mm,est_vx_mm_s,est_vy_mm_s,' ...
    'speed_mm_s,pred_x_mm,pred_y_mm,bearing_deg,servo_travel_deg,pwm_us,' ...
    'saturated,rate_limited,command_frame_hex,ack_frame_hex,ack_ok\n']);
n = numel(result.time_s);
for k = 1:n
    if result.commandValid(k)
        cmdHex = gimbal.hexString(result.commandFrames(k,:));
        ackHex = gimbal.hexString(result.ackFrames(k,:));
    else
        cmdHex = '';
        ackHex = '';
    end
    fprintf(fid,['%d,%.3f,%.0f,%.6f,%.6f,%.6f,%.6f,%d,%d,%s,' ...
        '%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%s,%s,%d\n'], ...
        k-1,result.time_s(k),result.pathSeed,result.truth_mm(k,1),result.truth_mm(k,2), ...
        result.trueVelocity_mm_s(k,1),result.trueVelocity_mm_s(k,2), ...
        result.detected1(k),result.detected2(k),result.trackingStatus{k}, ...
        result.estimated_mm(k,1),result.estimated_mm(k,2), ...
        result.velocity_mm_s(k,1),result.velocity_mm_s(k,2), ...
        result.speedEst_mm_s(k),result.predicted_mm(k,1),result.predicted_mm(k,2), ...
        result.bearing_deg(k),result.servoTravel_deg(k),result.pwm_us(k), ...
        result.saturated(k),result.rateLimited(k),cmdHex,ackHex,result.ackOk(k));
end
clear cleanupCsv;
fid2 = fopen(hexPath,'w','n','UTF-8');
assert(fid2 >= 0, 'track:ExportFailed','无法写入 %s',hexPath);
cleanupHex = onCleanup(@() fclose(fid2)); %#ok<NASGU>
fprintf(fid2,'# HLK-LD2450 dual-radar tracking -> 270deg pan servo protocol log\n');
fprintf(fid2,'# PTZ SOF=A5 5A VER=01 CRC16/CCITT-FALSE; every line is a complete frame\n');
fprintf(fid2,'# frame format: SOF VER TYPE SEQ_LE LEN_LE PAYLOAD CRC16_LE\n');
for k = 1:n
    if result.commandValid(k)
        fprintf(fid2,'TX %04d t=%.3fs %s\n',k-1,result.time_s(k), ...
            gimbal.hexString(result.commandFrames(k,:)));
        fprintf(fid2,'RX %04d t=%.3fs %s\n',k-1,result.time_s(k), ...
            gimbal.hexString(result.ackFrames(k,:)));
    end
end
fprintf(fid2,'TX STOP         %s\n',gimbal.hexString(result.stopFrame));
fprintf(fid2,'RX ACK          %s\n',gimbal.hexString(result.stopAckFrame));
clear cleanupHex;
files = struct('csv',csvPath,'hex',hexPath);
end
