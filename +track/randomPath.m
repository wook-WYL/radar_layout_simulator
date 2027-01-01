function [pathCfg, seedOut] = randomPath(seed, P, opts)
%RANDOMPATH 在可调矩形包络内随机生成一条平滑 Lissajous 路径（v4）。
%   [pathCfg,seedOut] = track.randomPath(seed,P,opts)
%   seed 省略/为空：自动随机（基于打乱RNG，并避免与上一次自动seed重复）；
%   seed 给定：完全可复现的确定性随机路径，便于日志/回归。
%   opts 默认 track.defaultConfig：pathEnvelopeX/Y 为包络边界（默认
%   X[-2800,2800],Y[600,4500]mm，已放大到ROI内大部分区域），中心在包络
%   中点±jitter半幅内随机；振幅按pathAmpFractionX/Y比例生成并保证不越出
%   包络；角频率由pathOmegaRange乘pathSpeedScale生成；相位随机±π。
%   频率/中心/幅值/相位每次随机，使形状/大小/速度/方向都不同；速度为解析导数。
if nargin < 2 || isempty(P), P = radar.defaultParams(); end
if nargin < 3 || isempty(opts), opts = track.defaultConfig(); end
oldRng = rng;
cleanup = onCleanup(@() rng(oldRng)); %#ok<NASGU>
persistent lastAutoSeed
if nargin < 1 || isempty(seed)
    candidate = [];
    for attempt = 1:20
        rng('shuffle','twister');
        candidate = randi([1, 2147483646]);
        if isempty(lastAutoSeed) || candidate ~= lastAutoSeed
            break;
        end
    end
    seedOut = candidate;
    lastAutoSeed = seedOut;
    rng(double(seedOut),'twister');
else
    assert(isnumeric(seed) && isscalar(seed) && isfinite(seed), ...
        'track:InvalidSeed','seed 必须是有限标量。');
    seedOut = double(seed);
    rng(mod(abs(round(seedOut)), 2147483646) + 1,'twister');
end

ex = opts.pathEnvelopeX_mm(:).'; ey = opts.pathEnvelopeY_mm(:).';
assert(numel(ex)==2 && numel(ey)==2 && all(isfinite([ex ey])) && ...
    ex(1) < ex(2) && ey(1) < ey(2), 'track:InvalidPathEnvelope', ...
    'pathEnvelopeX/Y 必须是有限递增二元素区间。');
assert(ex(1) >= P.roiX_mm(1)-1e-9 && ex(2) <= P.roiX_mm(2)+1e-9 && ...
    ey(1) >= P.roiY_mm(1)-1e-9 && ey(2) <= P.roiY_mm(2)+1e-9, ...
    'track:InvalidPathEnvelope', '随机轨迹包络必须位于监测 ROI 内。');
assert(numel(opts.pathAmpFractionX)==2 && numel(opts.pathAmpFractionY)==2 && ...
    all(opts.pathAmpFractionX >= 0) && all(opts.pathAmpFractionY >= 0) && ...
    all(opts.pathAmpFractionX <= 1) && all(opts.pathAmpFractionY <= 1) && ...
    opts.pathCenterJitterFraction >= 0 && opts.pathSpeedScale > 0, ...
    'track:InvalidPathConfig', '随机轨迹幅值比例/抖动/速度倍率配置无效。');
assert(opts.pathCenterJitterFraction + max(opts.pathAmpFractionX) <= 1+1e-9 && ...
    opts.pathCenterJitterFraction + max(opts.pathAmpFractionY) <= 1+1e-9, ...
    'track:InvalidPathConfig', '中心抖动+最大振幅比例之和不能超过1（否则会越出包络）。');
cx0 = mean(ex); cy0 = mean(ey);
hx = diff(ex)/2; hy = diff(ey)/2;
r = @(a,b) a + (b-a)*rand();
jit = opts.pathCenterJitterFraction;
pathCfg = struct();
pathCfg.name = 'randomEnvelopeLissajous';
pathCfg.center_mm = [cx0 + (2*rand()-1)*jit*hx; ...
                     cy0 + (2*rand()-1)*jit*hy];
pathCfg.ampX_mm = hx * r(opts.pathAmpFractionX(1),opts.pathAmpFractionX(2));
pathCfg.ampY_mm = hy * r(opts.pathAmpFractionY(1),opts.pathAmpFractionY(2));
pathCfg.omegaX_rad_s = r(opts.pathOmegaXRange(1),opts.pathOmegaXRange(2))*opts.pathSpeedScale;
pathCfg.omegaY_rad_s = r(opts.pathOmegaYRange(1),opts.pathOmegaYRange(2))*opts.pathSpeedScale;
pathCfg.phaseX_rad = (2*rand()-1)*pi;
pathCfg.phaseY_rad = (2*rand()-1)*pi;
pathCfg.seed = seedOut;
pathCfg.speedScale = opts.pathSpeedScale;
pathCfg.envelopeX_mm = ex;
pathCfg.envelopeY_mm = ey;
end
