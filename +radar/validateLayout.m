function report = validateLayout(pose1, pose2, P)
%VALIDATELAYOUT 检查封装碰撞、精确安全间隙、底板边界和偏航允许范围。
%   只评价布局合法性，不抛异常；几何结果始终返回给 GUI 展示。
tol = 1e-7;
A = radar.rectVertices(pose1, P);
B = radar.rectVertices(pose2, P);
collision = radar.satIntersect(A, B);
gap = radar.rectGap(pose1, pose2, P);
meetsGap = ~collision && gap >= P.minGap_mm - tol;
gapMargin = gap - P.minGap_mm;

% 底板：所有封装顶点须落在 [boardX(1), boardX(2)] x [boardY(1), boardY(2)] 内。
vertices = {A, B};
outOfBoard = false(1,2);
boardViolation = zeros(1,2);
boardMargin = zeros(1,2);
for k = 1:2
    V = vertices{k};
    margins = [V(:,1)-P.boardX_mm(1), P.boardX_mm(2)-V(:,1), ...
               V(:,2)-P.boardY_mm(1), P.boardY_mm(2)-V(:,2)];
    boardMargin(k) = min(margins(:));  % 负数表示越界量
    boardViolation(k) = max(0, -boardMargin(k));
    outOfBoard(k) = boardViolation(k) > tol;
end
withinBoard = ~any(outOfBoard);

yaws = [pose1.yaw pose2.yaw];
yawMargin = [min(yaws(1)-P.yawRange_deg(1), P.yawRange_deg(2)-yaws(1)), ...
             min(yaws(2)-P.yawRange_deg(1), P.yawRange_deg(2)-yaws(2))];
yawInRange = yawMargin >= -tol;
anglesOk = all(yawInRange);

valid = ~collision && meetsGap && withinBoard && anglesOk;
messages = {};
if collision
    messages{end+1} = '两雷达封装发生几何碰撞（实际间隙 0 mm）'; %#ok<AGROW>
elseif ~meetsGap
    messages{end+1} = sprintf('封装间隙 %.2f mm 小于最小要求 %.2f mm', gap, P.minGap_mm); %#ok<AGROW>
end
for k = 1:2
    if outOfBoard(k)
        messages{end+1} = sprintf('雷达%d封装超出安装底板 %.1f mm', k, boardViolation(k)); %#ok<AGROW>
    end
    if ~yawInRange(k)
        messages{end+1} = sprintf('雷达%d偏航角 %.1f° 超出允许范围 [%.1f°, %.1f°]', ...
            k, yaws(k), P.yawRange_deg(1), P.yawRange_deg(2)); %#ok<AGROW>
    end
end

if valid
    statusTitle = '安装约束通过';
    statusMessage = sprintf('无碰撞 · 最小间隙 %.2f mm（要求 ≥ %.2f mm）· 封装均在底板内', ...
        gap, P.minGap_mm);
else
    statusTitle = '布局不可用';
    statusMessage = strjoin(messages, '；');
end

report = struct();
report.valid = valid;
report.collision = collision;
report.gap_mm = gap;
report.requiredGap_mm = P.minGap_mm;
report.gapMargin_mm = gapMargin;
report.meetsGap = meetsGap;
report.outOfBoard = outOfBoard;
report.boardViolation_mm = boardViolation;
report.boardMargin_mm = boardMargin;
report.withinBoard = withinBoard;
report.yawInRange = yawInRange;
report.yawMargin_deg = yawMargin;
report.anglesOk = anglesOk;
report.statusTitle = statusTitle;
report.statusMessage = statusMessage;
report.messages = messages;
report.vertices1 = A;
report.vertices2 = B;
end
