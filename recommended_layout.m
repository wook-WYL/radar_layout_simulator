function layout = recommended_layout()
%RECOMMENDED_LAYOUT 自动生成的推荐布局（仅用于机械方案论证/后续云台标定）。
% 长度 mm，角度 deg；x/y 为封装几何中心，探测原点=封装前端面中心。
% 修改参数后应重新运行 radar.optimizeLayout 并重算，不要手工只改一个派生量。

layout = struct();
layout.modelVersion = 'radar-layout-recommendation/v2';
layout.radar1 = struct('x', -212.5, 'y', 6.25, 'yaw', 31.25);
layout.radar2 = struct('x', 212.5, 'y', 6.25, 'yaw', -31.25);
layout.gap_mm = 389.350298581;
layout.sensor_origin1_mm = [-201.08698832 25.0580611548];
layout.sensor_origin2_mm = [201.08698832 25.0580611548];
layout.coverageRatio = 0.98582;
layout.blindRatio = 0.01418;
layout.overlapOverCoverage = 0.392972347893;
layout.coveredArea_m2 = 39.4328;
layout.overlapArea_m2 = 15.496;
layout.blindArea_m2 = 0.5672;
layout.score = 0.728371333333;
layout.valid = true;
layout.conventions = struct('global','X right, Y forward','yawZero','+Y','yawPositive','toward +X/right','localOrigin','front-face center');
layout.note = 'v2: 按用户确认的官方裸模块44x15mm建模，较早的400x15/40mm假设已废弃。';
end