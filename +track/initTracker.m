function tracker = initTracker()
%INITTRACKER 初始化单主目标恒速Kalman航迹状态结构。
tracker = struct();
tracker.initialized = false;
tracker.x = zeros(4,1);            % [X;Y;VX;VY], mm, mm/s
tracker.P = zeros(4,4);
tracker.missedFrames = 0;
tracker.updates = 0;               % 接受量测/起始/更新次数
tracker.frames = 0;
tracker.status = 'lost';           % lost / tracking / coasting
tracker.lastUpdateFrame = 0;
end
