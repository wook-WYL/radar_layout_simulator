function predicted_mm = predictAt(tracker, lead_s)
%PREDICTAT 使用恒速Kalman估计外推 lead_s 秒后的全局位置（mm）。
%   仅做确定性状态外推（不返回协方差）；若航迹未建立返回 [NaN;NaN]。
assert(isnumeric(lead_s) && isscalar(lead_s) && isfinite(lead_s), ...
    'track:InvalidLead','lead_s 必须为有限标量。');
if ~isfield(tracker,'initialized') || ~tracker.initialized
    predicted_mm = [NaN; NaN];
    return;
end
x = tracker.x;
predicted_mm = [x(1) + x(3)*lead_s; x(2) + x(4)*lead_s];
end
