function text = renderResultMarkdown(S, titleText)
%RENDERRESULTMARKDOWN 将 makeResultStruct 快照渲染为易读 Markdown。
if nargin < 2 || isempty(titleText), titleText = '双 LD2450 布局仿真结果'; end
L = {};
L{end+1} = ['# ' titleText];
L{end+1} = '';
L{end+1} = sprintf('- 生成时间：%s', S.generated_at);
L{end+1} = sprintf('- 模型：封装 %.0f × %.0f mm；最小间隙 %.1f mm；FOV %.0f°；距离 %.0f–%.0f mm', ...
    S.model.packageLength_mm,S.model.packageWidth_mm,S.model.minimumGap_mm, ...
    S.model.fov_deg,S.model.minRange_mm,S.model.maxRange_mm);
L{end+1} = '- 探测原点：**封装前端面中心**（从封装中心沿前向偏移 L/2）。局部 x 向右、y 向前；yaw=0 朝全局 +Y，正值向右。';
L{end+1} = '- 面积口径：只在显式监测 ROI 内按同一栅格统计；绘制视野不进入面积分母。';
L{end+1} = '';
L{end+1} = '## 1. 安装布局与机械约束';
L{end+1} = '';
L{end+1} = '| 项目 | 雷达 1 | 雷达 2 |';
L{end+1} = '|---|---:|---:|';
L{end+1} = sprintf('| 封装中心 X (mm) | %.3f | %.3f |',S.layout.radar1.center_mm(1),S.layout.radar2.center_mm(1));
L{end+1} = sprintf('| 封装中心 Y (mm) | %.3f | %.3f |',S.layout.radar1.center_mm(2),S.layout.radar2.center_mm(2));
L{end+1} = sprintf('| 安装偏航角 (°) | %.3f | %.3f |',S.layout.radar1.yaw_deg,S.layout.radar2.yaw_deg);
L{end+1} = sprintf('| 探测原点 X（前端中心, mm） | %.3f | %.3f |',S.layout.radar1.sensor_origin_mm(1),S.layout.radar2.sensor_origin_mm(1));
L{end+1} = sprintf('| 探测原点 Y（前端中心, mm） | %.3f | %.3f |',S.layout.radar1.sensor_origin_mm(2),S.layout.radar2.sensor_origin_mm(2));
L{end+1} = sprintf('| 底板内余量 (mm) | %.3f | %.3f |',S.layout.radar1.board_margin_mm,S.layout.radar2.board_margin_mm);
L{end+1} = sprintf('| 底板达标 | %s | %s |',yesno(S.layout.radar1.within_board),yesno(S.layout.radar2.within_board));
L{end+1} = sprintf('| 偏航角合法 | %s | %s |',yesno(S.layout.radar1.yaw_in_range),yesno(S.layout.radar2.yaw_in_range));
L{end+1} = '';
L{end+1} = sprintf('- 两封装精确最小欧氏间隙：**%.4f mm**（要求 ≥ %.2f mm，余量 %.4f mm）', ...
    S.layout.gap_mm,S.layout.requiredGap_mm,S.layout.gapMargin_mm);
L{end+1} = sprintf('- 中心距：%.3f mm（仅参考；机械约束以旋转矩形真实间隙为准）',S.layout.center_distance_mm);
if S.layout.valid, validText = '合法'; else, validText = '非法（见下方违规详情）'; end
L{end+1} = sprintf('- 安装约束总体结论：**%s**',validText);
if ~S.layout.valid && ~isempty(S.layout.messages)
    L{end+1} = ['- 违规详情：' strjoin(S.layout.messages,'；')];
end
L{end+1} = '';
L{end+1} = '## 2. 覆盖、重叠与盲区';
L{end+1} = '';
L{end+1} = '| 指标 | 数值 |';
L{end+1} = '|---|---:|';
L{end+1} = sprintf('| 监测 ROI 面积 | %.4f m²（%.0f mm²） |',S.coverage.roiArea_m2,S.coverage.roiArea_mm2);
L{end+1} = sprintf('| 雷达 1 覆盖面积 | %.4f m² |',S.coverage.radar1Area_m2);
L{end+1} = sprintf('| 雷达 2 覆盖面积 | %.4f m² |',S.coverage.radar2Area_m2);
L{end+1} = sprintf('| 并集覆盖面积 | %.4f m² |',S.coverage.coveredArea_m2);
L{end+1} = sprintf('| 重叠面积 | %.4f m² |',S.coverage.overlapArea_m2);
L{end+1} = sprintf('| 盲区面积 | %.4f m² |',S.coverage.blindArea_m2);
L{end+1} = sprintf('| 覆盖率（并集/ROI） | %.4f%% |',100*S.coverage.coverageRatio);
L{end+1} = sprintf('| 盲区率（盲区/ROI） | %.4f%% |',100*S.coverage.blindRatio);
L{end+1} = sprintf('| 重叠面积 / 总覆盖面积 | %.4f%% |',100*S.coverage.overlapOverCoverage);
L{end+1} = sprintf('| 优先走廊覆盖率 | %.4f%% |',100*S.coverage.priorityCoverageRatio);
L{end+1} = sprintf('| 有效重叠率（优先走廊内重叠/走廊面积） | %.4f%% |',100*S.coverage.usefulOverlapRatio);
L{end+1} = sprintf('| 优先走廊重叠面积 | %.4f m² |',S.coverage.priorityOverlapArea_m2);
L{end+1} = '';
L{end+1} = sprintf('面积在 %.1f mm 栅格上数值积分得到，并用 20/10 mm 收敛性检查；盲区与覆盖面积都只限制在 ROI = X[%.0f, %.0f] mm, Y[%.0f, %.0f] mm 内。', ...
    S.coverage.gridStep_mm,S.model.roiX_mm(1),S.model.roiX_mm(2),S.model.roiY_mm(1),S.model.roiY_mm(2));
L{end+1} = '';
L{end+1} = '## 3. 布局评价';
L{end+1} = '';
L{end+1} = sprintf('- 评分公式：`%s`',S.scoreFormula);
L{end+1} = sprintf('- 权重：coverage=%.4g, blind=%.4g, usefulOverlap=%.4g', ...
    S.scoreWeights.coverage,S.scoreWeights.blind,S.scoreWeights.usefulOverlap);
L{end+1} = sprintf('- 评分：**%.6f**（仅当安装约束合法时可用于比较/优化）',S.score);
L{end+1} = '';
L{end+1} = '## 4. 动态目标换算快照';
L{end+1} = '';
L{end+1} = sprintf('- 全局目标坐标：(%.3f, %.3f) mm；状态：**%s**', ...
    S.target.target_global_mm(1),S.target.target_global_mm(2),S.target.state);
L{end+1} = sprintf('- 云台水平方位角：%.4f°（0°=+Y，右正左负）',S.target.bearing_deg);
L{end+1} = '';
L{end+1} = '| 量 | 雷达 1 | 雷达 2 |';
L{end+1} = '|---|---:|---:|';
L{end+1} = sprintf('| 探测状态 | %s | %s |',yesno(S.target.radar1.detected),yesno(S.target.radar2.detected));
L{end+1} = sprintf('| 局部 x (mm)（原点=前端中心，右正） | %.4f | %.4f |',S.target.radar1.local_mm(1),S.target.radar2.local_mm(1));
L{end+1} = sprintf('| 局部 y (mm)（前方为正） | %.4f | %.4f |',S.target.radar1.local_mm(2),S.target.radar2.local_mm(2));
L{end+1} = sprintf('| 距离 (mm) | %.4f | %.4f |',S.target.radar1.range_mm,S.target.radar2.range_mm);
L{end+1} = sprintf('| 局部角度 (°)（atan2d(x,y)） | %.4f | %.4f |',S.target.radar1.angle_deg,S.target.radar2.angle_deg);
L{end+1} = sprintf('| 反算全局坐标 (mm) | (%.4f, %.4f) | (%.4f, %.4f) |', ...
    S.target.radar1.global_estimate_mm(1),S.target.radar1.global_estimate_mm(2), ...
    S.target.radar2.global_estimate_mm(1),S.target.radar2.global_estimate_mm(2));
L{end+1} = '';
if S.target.both_detected
    L{end+1} = sprintf('- 双雷达均探测到时：两路全局估计差 %.3e mm，最大绝对误差 %.3e mm；双雷达共识位置 (%.4f, %.4f) mm。', ...
        S.target.dual_difference_mm,S.target.dual_max_error_mm,S.target.dual_global_estimate_mm(1),S.target.dual_global_estimate_mm(2));
else
    L{end+1} = '- 当前目标并非双雷达同时探测到，因此不报告“双雷达共识”差值（未探测通道的数值仅作局部坐标几何演示，不能当作有效量测）。';
end
L{end+1} = '';
L{end+1} = '## 5. 关键模型假设与使用边界';
L{end+1} = '';
L{end+1} = '- 本模型是俯视二维几何仿真，不包含 70° 垂直视场遮挡、墙体/障碍、多径、RCS、人体姿态、安装高度、震动、温度或雨雾影响。';
L{end+1} = '- 6000 mm 最大距离、200 mm 最小距离和 120° 扇形是任务初值与可配置仿真参数，并非对每台 LD2450 实测保证；实际必须做距离/角度/盲区标定。';
L{end+1} = '- 本结果按官方/用户确认的裸模块外形 44×15 mm（长边沿前方）计算；早期版本中的 400×15 mm / “40 mm”假设已废弃，长边半长偏移为 22 mm。';
L{end+1} = '- 雷达原始协议 X 正值为面向正前方时右侧、Y 正值前方；若实测镜像，修改 `P.protocol.xSign=-1` / `P.protocol.ySign`，不要在各模块中分别改公式。';
L{end+1} = '- 推荐参数只用于方案论证，不替代机械图纸公差、热设计、供电、EMC 和实测标定。';
L{end+1} = '';
text = strjoin(L,newline);
end

function s = yesno(tf)
if tf, s = '是'; else, s = '否'; end
end
