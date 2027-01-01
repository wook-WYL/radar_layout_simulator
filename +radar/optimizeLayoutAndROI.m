function result = optimizeLayoutAndROI(P, opts)
%OPTIMIZELAYOUTANDROI 交替优化安装布局与监测 ROI 尺寸（v3 联合设计）。
%   对给定 P 交替执行：
%      布局优化 -> 在该布局下优化 ROI（保持优先走廊/舵机可达/质量约束）
%      -> 用新 ROI 再优化布局 -> ... 直到 ROI 不再变化。
%   默认 P 的 ROI/布局已是 v3 的稳定解，正常一次迭代即收敛。该联合过程是
%   确定性启发式，不保证全局最优；目标/阈值改变会改变结果，需按工程重新确认。
if nargin < 1 || isempty(P), P = radar.defaultParams(); end
if nargin < 2 || isempty(opts), opts = struct(); end
if ~isfield(opts,'maxIterations') || isempty(opts.maxIterations), opts.maxIterations = 4; end
if ~isfield(opts,'progress') || isempty(opts.progress), opts.progress = []; end
radar.validateParams(P);
Pwork = P;
history = {};
converged = false;
for iter = 1:opts.maxIterations
    reportProgress(opts,iter,'optimizing layout under current ROI');
    layout = radar.optimizeLayout(Pwork);
    roi = radar.optimizeROI(Pwork,layout.bestPose1,layout.bestPose2);
    changed = abs(roi.roiX_mm(1)-Pwork.roiX_mm(1)) > 1e-9 || ...
              abs(roi.roiX_mm(2)-Pwork.roiX_mm(2)) > 1e-9 || ...
              abs(roi.roiY_mm(1)-Pwork.roiY_mm(1)) > 1e-9 || ...
              abs(roi.roiY_mm(2)-Pwork.roiY_mm(2)) > 1e-9;
    history{end+1} = struct('iteration',iter,'roiBefore',Pwork.roiX_mm, ...
        'roiBeforeY',Pwork.roiY_mm,'layout',layout,'roi',roi,'roiChanged',changed); %#ok<AGROW>
    Pnext = Pwork;
    Pnext.roiX_mm = roi.roiX_mm;
    Pnext.roiY_mm = roi.roiY_mm;
    radar.validateParams(Pnext);
    Pwork = Pnext;
    reportProgress(opts,iter,sprintf('ROI %dx%d mm, layout score %.6f', ...
        roi.roiWidth_mm,roi.roiDepth_mm,layout.bestScore));
    if ~changed
        converged = true;
        break;
    end
end
if ~converged
    % 达到迭代上限仍变化：在最终 ROI 上再做一次布局优化，保证输出自洽。
    layout = radar.optimizeLayout(Pwork);
    roi = radar.optimizeROI(Pwork,layout.bestPose1,layout.bestPose2);
end
result = struct();
result.P = Pwork;
result.layout = layout;
result.roi = roi;
result.bestPose1 = layout.bestPose1;
result.bestPose2 = layout.bestPose2;
result.bestStats = layout.bestStats;
result.bestScore = layout.bestScore;
result.bestReport = layout.bestReport;
result.roiX_mm = roi.roiX_mm;
result.roiY_mm = roi.roiY_mm;
result.iterations = numel(history);
result.converged = converged;
result.history = history;
result.method = 'alternating layout optimization + ROI size optimization to fixed point';
result.objective = ['layout: Score=w1*cov-w2*blind+w3*usefulOverlap; ' ...
    'ROI: maximize coveredArea s.t. contains priority, pan-servo-reachable corners, coverageRatio>=minCoverageRatio'];
end

function reportProgress(opts,iteration,message)
if ~isempty(opts.progress)
    try, opts.progress(iteration,message); catch, end
end
end
