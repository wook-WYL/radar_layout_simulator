function result = optimizeLayout(P, opts)
%OPTIMIZELAYOUT 有约束的双雷达安装布局自动搜索。
%   两阶段、确定性的基础 MATLAB 实现：
%   1) 对称族粗搜：同时遍历“外展”对称族 R1=(xSym-a,b,-θ),R2=(xSym+a,b,+θ)
%      与“内聚”对称族 R1=(xSym-a,b,+θ),R2=(xSym+a,b,-θ)，使小封装
%      情况下不会只从外展朝向起步而漏掉向内聚焦的对称解；
%   2) 取评分靠前的若干互相有差异的可行候选，做六自由度坐标模式搜索，
%      允许打破对称性；最后在 P.gridStep_mm 精细栅格上复评 top 候选。
%   仅合法布局可进入评分，非法候选得 -Inf。
%
%   result = radar.optimizeLayout(P)
%   result = radar.optimizeLayout(P, struct('progress',@(f,msg) ...))
if nargin < 1 || isempty(P)
    P = radar.defaultParams();
end
if nargin < 2 || isempty(opts)
    opts = struct();
end
if ~isfield(opts, 'progress') || isempty(opts.progress)
    opts.progress = [];
end
radar.validateParams(P);
tStart = tic;
S = P.search;
evalCount = 0;

% 初始布局在最终精细栅格上的基线。
initialReport = radar.validateLayout(P.radar1, P.radar2, P);
initialStats = radar.coverageStats(P, P.radar1, P.radar2, P.gridStep_mm);
initialScore = radar.scoreLayout(initialStats, P);

progress(opts, 0.02, '阶段 1/3 · 对称布局粗搜（机械约束过滤）');

% ---------- 阶段 1：对称族粗搜 -------------------------------------------
xSym = mean(P.boardX_mm);
aMax = min(abs(P.boardX_mm(1) - xSym), abs(P.boardX_mm(2) - xSym));
aVals = S.positionStep_mm : S.positionStep_mm : aMax;
yStart = ceil((P.boardY_mm(1)-1e-9) / S.positionStep_mm) * S.positionStep_mm;
yEnd = floor((P.boardY_mm(2)+1e-9) / S.positionStep_mm) * S.positionStep_mm;
bVals = yStart : S.positionStep_mm : yEnd;
thetaVals = 0 : S.yawStep_deg : 90;

coarseCandidates = {};
coarseScores = [];
feasibleCoarse = 0;
totalCoarse = 2 * numel(aVals) * numel(bVals) * numel(thetaVals);
coarseIndex = 0;
for orientation = [-1 +1] % -1: R1外展/R2外展；+1: R1内聚/R2内聚
    for a = aVals
        for b = bVals
            for theta = thetaVals
                coarseIndex = coarseIndex + 1;
                if orientation < 0
                    p1 = struct('x', xSym-a, 'y', b, 'yaw', -theta);
                    p2 = struct('x', xSym+a, 'y', b, 'yaw',  theta);
                else
                    p1 = struct('x', xSym-a, 'y', b, 'yaw',  theta);
                    p2 = struct('x', xSym+a, 'y', b, 'yaw', -theta);
                end
                report = radar.validateLayout(p1, p2, P);
                evalCount = evalCount + 1;
                if report.valid && all(report.boardMargin_mm >= S.minBoardMargin_mm - 1e-7)
                    stats = radar.coverageStats(P, p1, p2, S.coarseGridStep_mm);
                    score = radar.scoreLayout(stats, P);
                    feasibleCoarse = feasibleCoarse + 1;
                    coarseCandidates{end+1} = [p1 p2]; %#ok<AGROW>
                    coarseScores(end+1) = score; %#ok<AGROW>
                end
                if mod(coarseIndex, 200) == 0
                    progress(opts, 0.02 + 0.28*coarseIndex/totalCoarse, ...
                        sprintf('阶段 1/3 · 对称粗搜 %d / %d，可行 %d', ...
                        coarseIndex, totalCoarse, feasibleCoarse));
                end
            end
        end
    end
end

progress(opts, 0.31, sprintf('阶段 1/3 完成 · %d 个候选，%d 个满足安装约束', ...
    totalCoarse, feasibleCoarse));

if isempty(coarseCandidates)
    error('radar:NoFeasibleLayout', ...
        '当前底板/间隙/角度/装配余量参数下，外展/内聚对称粗搜没有找到合法布局；请放宽底板或检查参数。');
end

% 选互相有差异的 top seeds，避免全部落在同一个局部最优。
[sortedScores, order] = sort(coarseScores, 'descend');
seeds = {};
selectedMeta = zeros(3,0);
for k = 1:numel(order)
    item = coarseCandidates{order(k)};
    meta = [abs(item(1).x - xSym), item(1).y, -item(1).yaw];
    isDifferent = true;
    for j = 1:size(selectedMeta,2)
        if abs(meta(1)-selectedMeta(1,j)) < 50 && ...
           abs(meta(2)-selectedMeta(2,j)) < 50 && ...
           abs(meta(3)-selectedMeta(3,j)) < 10
            isDifferent = false;
            break;
        end
    end
    if isDifferent || numel(seeds) == 0
        seeds{end+1} = [item(1) item(2)]; %#ok<AGROW>
        selectedMeta(:,end+1) = meta; %#ok<AGROW>
    end
    if numel(seeds) >= S.maxSeeds
        break;
    end
end
% 初始布局也作为一个精修种子，保证最终解不劣于合理的任务书起点。
seeds{end+1} = [P.radar1 P.radar2];

% ---------- 阶段 2：六自由度坐标模式搜索 --------------------------------
progress(opts, 0.33, sprintf('阶段 2/3 · %d 个种子六自由度局部精修', numel(seeds)));
cache = containers.Map('KeyType','char','ValueType','any');
refineScores = zeros(1, numel(seeds));
refineResults = cell(1, numel(seeds));
maxIters = S.maxIterations;
seedCount = numel(seeds);
for sIdx = 1:seedCount
    xBest = toVector(seeds{sIdx});
    [scoreBest, statsBest, reportBest, evalCount] = ...
        evalPose(xBest, S.refineGridStep_mm, P, evalCount, cache);
    if ~isfinite(scoreBest)
        % 初始布局通常合法；若用户改参使其非法，则跳过，不影响粗搜可行解。
        refineScores(sIdx) = -Inf;
        refineResults{sIdx} = struct('pose',toPose(xBest),'score',-Inf, ...
            'stats',statsBest,'report',reportBest);
        continue;
    end
    x = xBest;
    step = [S.localStepXY_mm S.localStepXY_mm S.localStepYaw_deg ...
            S.localStepXY_mm S.localStepXY_mm S.localStepYaw_deg];
    for iter = 1:maxIters
        improved = false;
        for j = 1:6
            for dir = [1 -1]
                xt = x;
                xt(j) = xt(j) + dir * step(j);
                % 偏航角限制区间用无效候选过滤，避免进入不可安装方向。
                [xtScore, xtStats, xtReport, evalCount] = ...
                    evalPose(xt, S.refineGridStep_mm, P, evalCount, cache);
                if isfinite(xtScore) && xtScore > scoreBest + 1e-10
                    x = xt; scoreBest = xtScore; statsBest = xtStats; reportBest = xtReport;
                    improved = true;
                    break; % 该变量接受改进方向后转下一个变量
                end
            end
        end
        if ~improved
            step = step / 2;
            if step(1) <= S.minStepXY_mm && step(3) <= S.minStepYaw_deg
                break;
            end
        end
        if mod(iter, 5) == 0
            frac = 0.33 + 0.60 * ((sIdx-1) + iter/maxIters) / seedCount;
            progress(opts, min(frac,0.93), sprintf( ...
                '阶段 2/3 · 种子 %d/%d · 迭代 %d · 当前评分 %.4f', ...
                sIdx, seedCount, iter, scoreBest));
        end
    end
    refineScores(sIdx) = scoreBest;
    refineResults{sIdx} = struct('pose',toPose(x),'score',scoreBest, ...
        'stats',statsBest,'report',reportBest);
end

% ---------- 阶段 3：在最终精细栅格上复评 refined top 候选 ------------------
progress(opts, 0.95, '阶段 3/3 · 在最终栅格复评候选');
[~, refineOrder] = sort(refineScores, 'descend');
validRefined = refineOrder(isfinite(refineScores(refineOrder)));
if isempty(validRefined)
    error('radar:NoFeasibleLayout', '粗搜有合法布局，但精修阶段未能保留任何合法候选。');
end
% 精修阶段使用较粗栅格打分，存在离散化排序偏差；把全部（默认最多 7 个）
% 精修候选都放回最终栅格复评，而不是只复评前 3 个。
nFinal = min(8, numel(validRefined));
finalScores = -Inf(1,nFinal);
finalStats = cell(1,nFinal);
finalReports = cell(1,nFinal);
finalPoses = cell(1,nFinal);
for k = 1:nFinal
    poses = refineResults{validRefined(k)}.pose;
    fs2 = radar.coverageStats(P, poses(1), poses(2), P.gridStep_mm);
    finalScores(k) = radar.scoreLayout(fs2, P);
    finalStats{k} = fs2;
    finalReports{k} = radar.validateLayout(poses(1), poses(2), P);
    finalPoses{k} = poses;
    progress(opts, 0.95 + 0.045*k/nFinal, sprintf('阶段 3/3 · 复评 %d/%d', k, nFinal));
    drawnow;
end
[bestScore, bi] = max(finalScores);
bestPoses = finalPoses{bi};
bestStats = finalStats{bi};
bestReport = finalReports{bi};
if ~bestReport.valid
    error('radar:NoFeasibleLayout', '复评得到的最优候选不满足安装约束，请检查参数。');
end

result = struct();
result.bestPose1 = bestPoses(1);
result.bestPose2 = bestPoses(2);
result.bestStats = bestStats;
result.bestReport = bestReport;
result.bestScore = bestScore;
result.initialPose1 = P.radar1;
result.initialPose2 = P.radar2;
result.initialStats = initialStats;
result.initialReport = initialReport;
result.initialScore = initialScore;
result.scoreImprovement = bestScore - initialScore;
result.weights = P.weights;
result.scoreFormula = 'w_coverage*CoverageRatio - w_blind*BlindRatio + w_usefulOverlap*UsefulOverlapRatio';
result.refinedTop = nFinal;
result.seedCount = seedCount;
result.coarseCandidates = totalCoarse;
result.feasibleCoarse = feasibleCoarse;
result.evaluations = evalCount;
result.gridStepFine_mm = P.gridStep_mm;
result.gridStepCoarse_mm = S.coarseGridStep_mm;
result.gridStepRefine_mm = S.refineGridStep_mm;
result.method = '对称三参数粗搜 + 六自由度坐标模式搜索 + 最终栅格复评';
result.elapsed_s = toc(tStart);

progress(opts, 1.0, sprintf('优化完成 · 评分 %.4f · 用时 %.1f s', bestScore, result.elapsed_s));
end

function progress(opts, fraction, message)
if ~isempty(opts.progress)
    try
        opts.progress(max(0,min(1,fraction)), message);
    catch
        % 进度显示失败不应中断数值优化。
    end
end
end

function v = toVector(poses)
v = [poses(1).x poses(1).y poses(1).yaw poses(2).x poses(2).y poses(2).yaw];
end

function poses = toPose(x)
poses = [struct('x',x(1),'y',x(2),'yaw',x(3)), ...
         struct('x',x(4),'y',x(5),'yaw',x(6))];
end

function [score, stats, report, evalCount] = evalPose(xVec, gridStep, P, evalCount, cache)
key = sprintf('%.8f|%.8f|%.8f|%.8f|%.8f|%.8f|%.8f', xVec, gridStep);
if isKey(cache, key)
    item = cache(key);
    score = item.score; stats = item.stats; report = item.report; evalCount = evalCount + 1;
    return;
end
poses = toPose(xVec);
evalCount = evalCount + 1;
report = radar.validateLayout(poses(1), poses(2), P);
if ~report.valid || any(report.boardMargin_mm < P.search.minBoardMargin_mm - 1e-7)
    score = -Inf; stats = []; report = report;
else
    stats = radar.coverageStats(P, poses(1), poses(2), gridStep);
    score = radar.scoreLayout(stats, P);
end
cache(key) = struct('score',score,'stats',stats,'report',report);
end
