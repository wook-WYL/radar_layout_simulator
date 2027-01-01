function cfg = defaultConfig()
%DEFAULTCONFIG 目标跟踪/云台仿真默认参数（可在测试或 GUI 中覆盖）。
cfg = struct();
cfg.dt_s = 0.1;                    % 对应 LD2450 默认10Hz上报
cfg.duration_s = 24;               % 24s闭环演示；density=241点
cfg.seed = 42;                     % 非随机路径/回归时的测量噪声seed；随机模式下记录实际runSeed
cfg.randomizePath = true;          % v3/v4: 每次运行在可调包络内随机生成平滑路径
cfg.pathSeed = [];                 % [] = 每次自动随机；给定标量seed=可复现（测试/构建）
% v4：放大随机轨迹并开放参数调节。轨迹被约束在以下矩形包络内；中心/幅值/
% 频率/相位仍随机。默认包络放大到ROI内大部分可用跟踪区（X±2800,Y600..4500mm，
% 宽度是v3的约1.9倍）；不再局限在较小的priority走廊内。GUI“轨迹”页可调
% 中心/半宽/半高/速度倍率/seed；速度倍率默认0.70以保持大范围运动的可跟踪性。
cfg.pathEnvelopeX_mm = [-2800 2800];
cfg.pathEnvelopeY_mm = [600 4500];
cfg.pathCenterJitterFraction = 0.05; % 随机中心相对半宽/半高的抖动比例
cfg.pathAmpFractionX = [0.65 0.94];  % X振幅占包络半宽比例范围
cfg.pathAmpFractionY = [0.55 0.92];  % Y振幅占包络半高比例范围
cfg.pathOmegaXRange = [0.35 0.65];   % rad/s（乘pathSpeedScale）
cfg.pathOmegaYRange = [0.24 0.48];
cfg.pathSpeedScale = 0.70;           % 轨迹速度倍率（频率同比缩放）
cfg.processAccelStd_mm_s2 = 300;   % 跟踪器假定目标机动（CV模型过程噪声）
cfg.measurementStd_mm = 55;        % 跟踪器测量噪声假设（每轴1σ，mm）
cfg.gateChi2 = 13.816;             % 2自由度卡方99.9%门限
cfg.fusionRadius_mm = 350;         % 同一帧两雷达同一目标观测的融合半径
cfg.initVelocityStd_mm_s = 900;    % 航迹起始速度不确定度
cfg.initFocus_mm = [0; 3000];      % 多目标/杂波时首帧选择靠近该点的检测
cfg.maxMissedFrames = 10;          % 连续丢失10帧(1s)后撤销航迹
cfg.radarNoiseStd_mm = 35;         % 模拟雷达局部x/y量测噪声（每轴1σ）
cfg.radarResolutionMm = 320;       % 模拟上报的官方距离门大小字段
cfg.dropoutWindows_s = [7.4 7.9; 15.2 15.6; 20.3 20.9]; % 遮挡丢帧段（用于预测演示）
% randomizePath=false 时使用此固定回归路径；true 时由 track.randomPath 按包络覆盖。
cfg.path = struct('name','priorityCorridorLissajous', ...
    'center_mm',[0; 3000], 'ampX_mm',1500, 'ampY_mm',1000, ...
    'omegaX_rad_s',0.50, 'omegaY_rad_s',0.33, ...
    'phaseX_rad',0, 'phaseY_rad',0.40);
cfg.gimbal = gimbal.defaultConfig();
cfg.gimbal.lookahead_s = 0.18;     % 预测提前量（秒）；控制用估计位置+速度外推
end
