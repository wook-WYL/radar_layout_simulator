function score = scoreLayout(stats, P)
%SCORELAYOUT 布局评价函数：
%   Score = w1*CoverageRatio - w2*BlindRatio + w3*UsefulOverlapRatio
%   CoverageRatio = ROI 并集覆盖面积 / ROI 面积
%   BlindRatio    = ROI 内盲区面积 / ROI 面积
%   UsefulOverlap = 优先关注区（目标运动走廊）内重叠面积 / 优先区面积
%   权重来自 P.weights，可配置；这里不把“重叠越大越好”直接作为目标。
w = P.weights;
scoreTerms = [w.coverage w.blind w.usefulOverlap];
assert(isnumeric(scoreTerms) && all(isfinite(scoreTerms)) && all(scoreTerms >= 0) && ...
    sum(scoreTerms) > 0, 'radar:InvalidWeights', '评分权重须非负、有限且不全为 0。');
required = {'coverageRatio','blindRatio','usefulOverlapRatio'};
for k = 1:numel(required)
    assert(isfield(stats, required{k}), 'radar:InvalidStats', 'stats 缺少字段 %s。', required{k});
end
score = w.coverage * stats.coverageRatio - w.blind * stats.blindRatio + ...
        w.usefulOverlap * stats.usefulOverlapRatio;
end
