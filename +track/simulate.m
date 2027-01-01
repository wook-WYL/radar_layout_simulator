function result = simulate(P, cfg)
%SIMULATE 双雷达官方串口报文 -> 解析 -> Kalman跟踪 -> 预测 -> 270°云台闭环仿真。
%   result = track.simulate(P)
%   result = track.simulate(P,cfg)  % cfg 可只覆盖部分 track.defaultConfig 字段
%
%   重要：雷达数据在内部严格生成/解析为 LD2450 官方30字节帧（AA FF 03 00 ... 55 CC），
%   坐标按官方符号位编码、速度cm/s；每个10Hz帧再解码进入跟踪器。发送到云台的
%   二进制命令帧同时经过 gimbal.VirtualServo 回环并校验 ACK。
%   v3 默认 randomizePath=true：每次运行在优先走廊内随机生成一条Lissajous路径；
%   每次实际使用的种子保存在 result.pathSeed/config.path，可通过 pathSeed 指定复现。
if nargin < 1 || isempty(P), P = radar.defaultParams(); end
radar.validateParams(P);
cfgBase = track.defaultConfig();
if nargin < 2 || isempty(cfg)
    cfg = cfgBase;
else
    cfg = mergeConfig(cfgBase,cfg);
end
dt = cfg.dt_s;
n = floor(cfg.duration_s/dt + 1e-9) + 1;
t = (0:n-1).' * dt;

% ---- 路径随机化/RNG管理（先选路径seed，再用于测量噪声） -------------------
oldRng = rng;
cleanupRng = onCleanup(@() rng(oldRng)); %#ok<NASGU>
if cfg.randomizePath
    [cfg.path, runSeed] = track.randomPath(cfg.pathSeed,P,cfg);
    cfg.seed = runSeed;
else
    runSeed = double(cfg.seed);
end
rng(double(runSeed),'twister');

% ---- 真值轨迹、测量噪声 ------------------------------------------------
truth = zeros(n,2); trueVel = zeros(n,2);
for k = 1:n
    [posTrue, velTrue] = track.trajectory(cfg.path,t(k));
    truth(k,:) = posTrue(:).';
    trueVel(k,:) = velTrue(:).';
end
noise1 = cfg.radarNoiseStd_mm * randn(n,2);
noise2 = cfg.radarNoiseStd_mm * randn(n,2);
noise = {noise1,noise2};
poses = {P.radar1,P.radar2};

% ---- 结果数组 ------------------------------------------------------------
frame1 = zeros(n,30,'uint8'); frame2 = zeros(n,30,'uint8');
detected1 = false(n,1); detected2 = false(n,1);
parsedCount1 = zeros(n,1); parsedCount2 = zeros(n,1);
status = cell(n,1);
estimated = NaN(n,2); velocity = NaN(n,2);
positionStd = NaN(n,1); velocityStd = NaN(n,1); speedEst = NaN(n,1);
predicted = NaN(n,2); bearing = NaN(n,1);
trackerUpdated = false(n,1); missedFrames = zeros(n,1);
usedMeasurements = zeros(n,1); mahalanobis = NaN(n,1); innovation = NaN(n,1);
commandValid = false(n,1); commandTravel = NaN(n,1); targetTravel = NaN(n,1);
servoTravel = NaN(n,1); pwm = NaN(n,1); saturated = false(n,1); rateLimited = false(n,1);
commandFrames = zeros(n,16,'uint8'); ackFrames = zeros(n,14,'uint8');
ackOk = false(n,1); ackSeq = NaN(n,1); actualBearing = NaN(n,1);

parser1 = ld2450.StreamParser();
parser2 = ld2450.StreamParser();
parsers = {parser1,parser2};
tracker = track.initTracker();
gimbalCtrl = [];
gimbalCfg = cfg.gimbal;
virtualServo = gimbal.VirtualServo(gimbalCfg);

for k = 1:n
    tk = t(k);
    isDropout = false;
    for w = 1:size(cfg.dropoutWindows_s,1)
        if tk >= cfg.dropoutWindows_s(w,1) && tk < cfg.dropoutWindows_s(w,2)
            isDropout = true;
            break;
        end
    end
    measurements = struct('global_mm',{},'radarId',{},'local_mm',{}, ...
        'speed_cm_s',{},'range_mm',{},'angle_deg',{},'distance_resolution_mm',{});
    for r = 1:2
        pose = poses{r};
        [inside, cinfo] = radar.coveragePoint(truth(k,:).', pose, P);
        frame = [];
        if inside && ~isDropout
            G = radar.poseToGeometry(pose,P);
            localTrue = radar.globalToLocal(truth(k,:).', pose, P);
            localNoisy = localTrue + noise{r}(k,:).';
            % 仿真原始上报(reported raw)值；若 P.protocol.xSign=-1 则原始值镜像，
            % 解析/标定后 protocolToLocal 仍还原为规范局部读数。
            raw = [P.protocol.xSign*localNoisy(1); P.protocol.ySign*localNoisy(2)];
            unitVec = (truth(k,:).' - G.origin_mm) / norm(truth(k,:).' - G.origin_mm);
            radial_mm_s = dot(trueVel(k,:), unitVec);
            tgt = struct('x_mm',round(raw(1)),'y_mm',round(raw(2)), ...
                'speed_cm_s',round(radial_mm_s/10), ...
                'distance_resolution_mm',cfg.radarResolutionMm);
            frame = ld2450.encodeReportFrame(tgt);
        end
        if isempty(frame), frame = ld2450.encodeReportFrame([]); end
        parsed = parsers{r}.push(frame);
        if isempty(parsed)
            error('track:ProtocolSimulation','内部模拟帧未被解析器接受（第%d帧雷达%d）。',k,r);
        end
        pframe = parsed(1);
        if r == 1
            detected1(k) = inside && ~isDropout;
            frame1(k,:) = frame;
            parsedCount1(k) = pframe.targetCount;
        else
            detected2(k) = inside && ~isDropout;
            frame2(k,:) = frame;
            parsedCount2(k) = pframe.targetCount;
        end
        for j = 1:pframe.targetCount
            tt = pframe.targets(j);
            localCal = radar.protocolToLocal([tt.x_mm; tt.y_mm], P);
            globalPt = radar.localToGlobal(localCal, pose, P);
            m = struct();
            m.global_mm = globalPt(:);
            m.radarId = r;
            m.local_mm = localCal(:);
            m.speed_cm_s = tt.speed_cm_s;
            m.range_mm = hypot(localCal(1),localCal(2));
            m.angle_deg = atan2d(localCal(1),localCal(2));
            m.distance_resolution_mm = tt.distance_resolution_mm;
            measurements(end+1) = m; %#ok<AGROW>
        end
    end

    [tracker, info] = track.updateTracker(tracker, measurements, cfg);
    status{k} = info.status;
    trackerUpdated(k) = info.updated;
    missedFrames(k) = tracker.missedFrames;
    usedMeasurements(k) = info.usedMeasurements;
    mahalanobis(k) = info.mahalanobis;
    innovation(k) = info.innovation_mm;
    if info.initialized
        estimated(k,:) = info.estimated_mm.';
        velocity(k,:) = info.velocity_mm_s.';
        positionStd(k) = info.positionStd_mm;
        velocityStd(k) = info.velocityStd_mm_s;
        speedEst(k) = info.speed_mm_s;
        predicted(k,:) = track.predictAt(tracker,gimbalCfg.lookahead_s).';
        bearing(k) = radar.gimbalBearing(predicted(k,:).', P);
        [gimbalCtrl, cmd] = gimbal.controllerStep(gimbalCtrl, bearing(k), dt, gimbalCfg);
    else
        [gimbalCtrl, cmd] = gimbal.controllerStep(gimbalCtrl, NaN, dt, gimbalCfg);
    end
    servoTravel(k) = cmd.servoTravel_deg;
    pwm(k) = cmd.pwm_us;
    if cmd.valid
        commandValid(k) = true;
        targetTravel(k) = cmd.targetTravel_deg;
        saturated(k) = cmd.saturated;
        rateLimited(k) = cmd.rateLimited;
        angleCdeg = round(cmd.servoTravel_deg*100);
        frame = gimbal.buildPanFrame(angleCdeg, gimbalCfg.ttl_ms, true, cmd.sequence);
        commandFrames(k,:) = frame;
        ack = virtualServo.applyFrame(frame);
        ackFrames(k,:) = ack;
        ad = gimbal.decodeAckFrame(ack);
        ackOk(k) = ad.ok && ad.seq == cmd.sequence && ...
            ad.appliedAngleCdeg == angleCdeg;
        ackSeq(k) = ad.seq;
        % 舵机模型实际行程应与命令一致（量化到0.01°）。
        actualBearing(k) = (virtualServo.Travel_deg - gimbalCfg.centerTravel_deg) / gimbalCfg.direction;
    end
end

stopSeq = mod(gimbalCtrl.commandCount,65536);
stopFrame = gimbal.buildStopFrame(stopSeq);
stopAck = virtualServo.applyFrame(stopFrame);
stopAckDecoded = gimbal.decodeAckFrame(stopAck);

% ---- 误差与预测指标 -----------------------------------------------------
future = zeros(n,2);
for k = 1:n
    ff = track.trajectory(cfg.path,t(k)+gimbalCfg.lookahead_s);
    future(k,:) = ff.';
end
err = hypot(estimated(:,1)-truth(:,1), estimated(:,2)-truth(:,2));
velErr = hypot(velocity(:,1)-trueVel(:,1), velocity(:,2)-trueVel(:,2));
predErr = hypot(predicted(:,1)-future(:,1), predicted(:,2)-future(:,2));
finiteEst = isfinite(err);
finitePred = isfinite(predErr);
if any(finiteEst)
    sortedErr = sort(err(finiteEst));
    meanErr = mean(err(finiteEst));
    rmsErr = sqrt(mean(err(finiteEst).^2));
    p95Err = sortedErr(max(1,ceil(0.95*numel(sortedErr))));
    maxErr = max(err(finiteEst));
    meanVelErr = mean(velErr(isfinite(velErr)));
else
    meanErr = NaN; rmsErr = NaN; p95Err = NaN; maxErr = NaN; meanVelErr = NaN;
end
if any(finitePred)
    meanPredErr = mean(predErr(finitePred));
    rmsPredErr = sqrt(mean(predErr(finitePred).^2));
else
    meanPredErr = NaN; rmsPredErr = NaN;
end
if any(commandValid)
    travelMin = min(servoTravel(commandValid));
    travelMax = max(servoTravel(commandValid));
    pwmMin = min(pwm(commandValid));
    pwmMax = max(pwm(commandValid));
else
    travelMin = gimbalCfg.initialTravel_deg; travelMax = travelMin;
    pwmMin = round(gimbal.travelToPwm(travelMin,gimbalCfg)); pwmMax = pwmMin;
end

result = struct();
result.P = P;
result.config = cfg;
result.pathSeed = runSeed;
result.randomizedPath = logical(cfg.randomizePath);
result.pathConfig = cfg.path;
result.time_s = t;
result.truth_mm = truth;
result.trueVelocity_mm_s = trueVel;
result.detected1 = detected1;
result.detected2 = detected2;
result.rawFrame1 = frame1;
result.rawFrame2 = frame2;
result.parsedTargetCount1 = parsedCount1;
result.parsedTargetCount2 = parsedCount2;
result.trackingStatus = status;
result.trackerUpdated = trackerUpdated;
result.usedMeasurements = usedMeasurements;
result.mahalanobis = mahalanobis;
result.innovation_mm = innovation;
result.missedFrames = missedFrames;
result.estimated_mm = estimated;
result.velocity_mm_s = velocity;
result.positionStd_mm = positionStd;
result.velocityStd_mm_s = velocityStd;
result.speedEst_mm_s = speedEst;
result.predicted_mm = predicted;
result.futureTruth_mm = future;
result.bearing_deg = bearing;
result.actualBearing_deg = actualBearing;
result.commandValid = commandValid;
result.targetTravel_deg = targetTravel;
result.servoTravel_deg = servoTravel;
result.pwm_us = pwm;
result.saturated = saturated;
result.rateLimited = rateLimited;
result.commandFrames = commandFrames;
result.ackFrames = ackFrames;
result.ackOk = ackOk;
result.ackSeq = ackSeq;
result.stopFrame = stopFrame;
result.stopAckFrame = stopAck;
result.stopAckOk = stopAckDecoded.ok;
result.stopAckDecoded = stopAckDecoded;
result.finalTracker = tracker;
result.virtualServo = struct('Travel_deg',virtualServo.Travel_deg, ...
    'Enabled',virtualServo.Enabled,'CommandsAccepted',virtualServo.CommandsAccepted, ...
    'StopReceived',virtualServo.StopReceived,'LastSeq',virtualServo.LastSeq);
result.streamParser = struct('radar1FramesDecoded',parser1.FramesDecoded, ...
    'radar2FramesDecoded',parser2.FramesDecoded, ...
    'radar1InvalidFrames',parser1.InvalidFrames, ...
    'radar2InvalidFrames',parser2.InvalidFrames);
result.metrics = struct( ...
    'frames',n, ...
    'detectionRate1',mean(detected1), 'detectionRate2',mean(detected2), ...
    'anyDetectionRate',mean(detected1|detected2), ...
    'trackAvailableRate',mean(~strcmp(status,'lost')), ...
    'trackingUpdateRate',mean(trackerUpdated), ...
    'meanPositionError_mm',meanErr,'rmsPositionError_mm',rmsErr, ...
    'p95PositionError_mm',p95Err,'maxPositionError_mm',maxErr, ...
    'meanVelocityError_mm_s',meanVelErr, ...
    'meanPredictionError_mm',meanPredErr,'rmsPredictionError_mm',rmsPredErr, ...
    'lookahead_s',gimbalCfg.lookahead_s, ...
    'meanEstimatedSpeed_mm_s',mean(speedEst(isfinite(speedEst))), ...
    'maxSaturatedFrames',nnz(commandValid & saturated), ...
    'maxRateLimitedFrames',nnz(commandValid & rateLimited), ...
    'commandFrames',nnz(commandValid),'ackOkFrames',nnz(commandValid & ackOk), ...
    'servoTravelMin_deg',travelMin,'servoTravelMax_deg',travelMax, ...
    'pwmMin_us',pwmMin,'pwmMax_us',pwmMax, ...
    'stopAckOk',stopAckDecoded.ok);
end

function out = mergeConfig(base, over)
out = base;
names = fieldnames(over);
for i = 1:numel(names)
    name = names{i};
    value = over.(name);
    if isfield(out,name) && isstruct(out.(name)) && isstruct(value) && ...
            isscalar(out.(name)) && isscalar(value)
        out.(name) = mergeConfig(out.(name),value);
    else
        out.(name) = value;
    end
end
end
