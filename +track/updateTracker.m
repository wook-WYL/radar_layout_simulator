function [tracker, info] = updateTracker(tracker, measurements, cfg)
%UPDATETRACKER 单主目标恒速Kalman滤波 + 最近邻马氏门限 + 双雷达观测融合。
%   tracker：track.initTracker 返回/上一步返回。
%   measurements：struct 数组，字段 global_mm(2x1,mm), radarId；
%                 空数组表示当前帧两雷达均无目标。
%   cfg：track.defaultConfig（或覆盖后的同字段struct）。
%   info：本帧更新诊断（predicted/estimated/velocity/status/usedMeasurements 等）。
%
%   算法：
%   1) CV模型一步预测：x=[X;Y;VX;VY]，F、Q由dt和过程加速度σa构造；
%   2) 对每个全局观测 z 计算新息 d=z-Hx⁻、S=H P⁻ H'+R、d²=d'S⁻¹d；
%      仅 d²<=gateChi2 者进入候选（离群/遮挡不污染航迹）；
%   3) 若多个雷达同时探测，取马氏最近的候选，并合并距其 <=fusionRadius_mm
%      的同帧观测为加权均值（等权平均，R_eff=R/m）；Joseph形式更新协方差；
%   4) 无有效观测时进入 coasting（仅预测、missedFrames+1）；连续丢失超过
%      maxMissedFrames 后撤销航迹回到 lost，下一有效观测重新起始。
%   5) 未建航迹时，从当前全部观测中选靠近 initFocus_mm 的点起始，速度0、
%      速度方差大，后续帧由预测-更新自动学习速度。

if nargin < 2 || isempty(measurements)
    measurements = struct('global_mm',{},'radarId',{});
end
if ~isstruct(tracker) || ~isfield(tracker,'initialized')
    tracker = track.initTracker();
end
dt = cfg.dt_s;
assert(dt > 0 && isfinite(dt), 'track:InvalidConfig','dt_s 必须为正。');
nMeas = numel(measurements);
z = zeros(nMeas,2);
radarIds = zeros(nMeas,1);
for k = 1:nMeas
    g = measurements(k).global_mm;
    assert(isnumeric(g) && numel(g)==2 && all(isfinite(g(:))), ...
        'track:InvalidMeasurement','measurement.global_mm 须为有限二维坐标。');
    z(k,:) = g(:).';
    if isfield(measurements,'radarId'), radarIds(k) = measurements(k).radarId; end
end

F = [1 0 dt 0; 0 1 0 dt; 0 0 1 0; 0 0 0 1];
sa = cfg.processAccelStd_mm_s2;
Q = sa^2 * [dt^4/4 0 dt^3/2 0; ...
            0 dt^4/4 0 dt^3/2; ...
            dt^3/2 0 dt^2 0; ...
            0 dt^3/2 0 dt^2];
H = [1 0 0 0; 0 1 0 0];
R = (cfg.measurementStd_mm^2) * eye(2);

info = struct('initialized',false,'updated',false,'status','lost', ...
    'estimated_mm',[NaN;NaN],'velocity_mm_s',[NaN;NaN],'speed_mm_s',NaN, ...
    'positionStd_mm',NaN,'velocityStd_mm_s',NaN,'usedMeasurements',0, ...
    'usedRadarIds',zeros(1,0),'mahalanobis',NaN,'innovation_mm',NaN, ...
    'measurementResidual_mm',NaN,'missedFrames',tracker.missedFrames, ...
    'predicted_mm',[NaN;NaN],'reinitialized',false);
tracker.frames = tracker.frames + 1;
updated = false;

if ~tracker.initialized
    if nMeas == 0
        tracker.status = 'lost';
        tracker.missedFrames = 0;
        info.status = 'lost';
    else
        % 航迹起始：选择接近初始关注点的观测；同帧空间近邻融合。
        distFocus = hypot(z(:,1)-cfg.initFocus_mm(1), z(:,2)-cfg.initFocus_mm(2));
        [~,ibest] = min(distFocus);
        cl = hypot(z(:,1)-z(ibest,1), z(:,2)-z(ibest,2)) <= cfg.fusionRadius_mm;
        used = find(cl);
        zF = mean(z(used,:),1).';
        R_eff = R/numel(used);
        x0 = [zF; 0; 0];
        P0 = blkdiag(R_eff, (cfg.initVelocityStd_mm_s^2)*eye(2));
        tracker.x = x0; tracker.P = P0;
        tracker.initialized = true; tracker.missedFrames = 0;
        tracker.updates = tracker.updates + 1;
        tracker.lastUpdateFrame = tracker.frames;
        tracker.status = 'tracking';
        updated = true;
        info.updated = true; info.reinitialized = true;
        info.usedMeasurements = numel(used);
        info.usedRadarIds = radarIds(used).';
        info.mahalanobis = 0;
        info.innovation_mm = 0;
        info.measurementResidual_mm = norm(zF-x0(1:2));
    end
else
    xPred = F * tracker.x;
    PPred = F * tracker.P * F.' + Q;
    info.predicted_mm = xPred(1:2);
    if nMeas > 0
        S = H*PPred*H.' + R;
        Sinv = S \ eye(2);
        d2 = zeros(nMeas,1);
        for k = 1:nMeas
            inno = z(k,:).' - xPred(1:2);
            d2(k) = inno.' * Sinv * inno;
        end
        accepted = find(d2 <= cfg.gateChi2);
        if ~isempty(accepted)
            [~,jmin] = min(d2(accepted));
            ibest = accepted(jmin);
            cluster = false(nMeas,1);
            cluster(accepted) = hypot(z(accepted,1)-z(ibest,1), ...
                                      z(accepted,2)-z(ibest,2)) <= cfg.fusionRadius_mm;
            used = find(cluster);
            zF = mean(z(used,:),1).';
            R_eff = R / numel(used);
            S_eff = H*PPred*H.' + R_eff;
            K = PPred*H.' / S_eff;
            innoFused = zF - xPred(1:2);
            xNew = xPred + K*innoFused;
            I4 = eye(4);
            A = I4 - K*H;
            PNew = A*PPred*A.' + K*R_eff*K.';
            PNew = (PNew + PNew.')/2;
            tracker.x = xNew; tracker.P = PNew;
            tracker.missedFrames = 0;
            tracker.updates = tracker.updates + 1;
            tracker.lastUpdateFrame = tracker.frames;
            tracker.status = 'tracking';
            updated = true;
            info.updated = true;
            info.usedMeasurements = numel(used);
            info.usedRadarIds = radarIds(used).';
            info.mahalanobis = d2(ibest);
            info.innovation_mm = norm(innoFused);
            info.measurementResidual_mm = norm(zF-xNew(1:2));
        else
            tracker.x = xPred; tracker.P = PPred;
            tracker.missedFrames = tracker.missedFrames + 1;
             if tracker.missedFrames > cfg.maxMissedFrames
                tracker.initialized = false;
                tracker.x = zeros(4,1); tracker.P = zeros(4,4);
                tracker.status = 'lost';
            else
                tracker.status = 'coasting';
            end
        end
    else
        tracker.x = xPred; tracker.P = PPred;
        tracker.missedFrames = tracker.missedFrames + 1;
        if tracker.missedFrames > cfg.maxMissedFrames
            tracker.initialized = false;
            tracker.x = zeros(4,1); tracker.P = zeros(4,4);
            tracker.status = 'lost';
        else
            tracker.status = 'coasting';
        end
    end
end

info.status = tracker.status;
info.initialized = tracker.initialized;
info.missedFrames = tracker.missedFrames;
if tracker.initialized
    info.estimated_mm = tracker.x(1:2);
    info.velocity_mm_s = tracker.x(3:4);
    info.speed_mm_s = hypot(tracker.x(3),tracker.x(4));
    info.positionStd_mm = sqrt(trace(tracker.P(1:2,1:2)));
    info.velocityStd_mm_s = sqrt(trace(tracker.P(3:4,3:4)));
else
    info.status = 'lost';
    info.estimated_mm = [NaN;NaN];
    info.velocity_mm_s = [NaN;NaN];
    info.speed_mm_s = NaN;
end
end
