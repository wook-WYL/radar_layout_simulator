function frame = buildStopFrame(seq)
%BUILDSTOPFRAME 构造 DISABLE/STOP(0x02) 无载荷安全停用帧。
%   MCU 收到合法STOP后立即关闭舵机PWM输出/释放扭矩（由下位机按机械安全定义）。
if nargin < 1 || isempty(seq), seq = 0; end
G = gimbal.defaultConfig();
frame = gimbal.encodeFrame(G.cmdDisable, seq, zeros(1,0,'uint8'));
end
