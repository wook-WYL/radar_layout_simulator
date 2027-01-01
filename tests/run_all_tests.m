function report = run_all_tests(writeReport)
%RUN_ALL_TESTS 双雷达几何/坐标/覆盖/优化的无工具箱自动验证。
%   在项目根目录运行：
%       results = run_all_tests;
%       run_all_tests;        % 同时写 output/test_report.json 与 docs/test_report.md
%   所有检查用显式数值断言；任一失败将在报告中记录并使命令报错。

if nargin < 1
    writeReport = true;
end
rootDir = fileparts(fileparts(mfilename('fullpath')));
if isempty(rootDir), rootDir = pwd; end
oldDir = pwd;
cleanupDir = onCleanup(@() cd(oldDir)); %#ok<NASGU>
cd(rootDir);

checkCount = 0;
currentGroup = '';
checkLog = struct('group',{},'message',{},'passed',{});
groupDefs = { ...
    '封装几何约束（SAT + 精确间隙 + 板边界）', @test_package_geometry; ...
    '坐标转换与协议符号适配',                 @test_coordinates; ...
    '探测区域、ROI 面积与栅格收敛',          @test_coverage; ...
    '自动布局优化与推荐可行性',              @test_optimizer; ...
    'LD2450官方串口帧编解码与流式解析',       @test_ld2450_protocol; ...
    '270°云台映射、CRC与上下位机帧协议',      @test_gimbal_protocol; ...
    '目标跟踪/预测与串口闭环仿真',            @test_tracking; ...
    'GUI 交互、动态目标与实时重绘',          @test_gui; ...
    '推荐保存与导出产物一致性',              @test_deliverables};
groupResults = struct('name',{},'passed',{},'checks',{},'duration_s',{},'error',{});
tAll = tic;
P = radar.defaultParams();

for g = 1:size(groupDefs,1)
    currentGroup = groupDefs{g,1};
    before = checkCount;
    groupTimer = tic;
    errMsg = '';
    passed = true;
    try
        groupDefs{g,2}();
    catch ME
        passed = false;
        errMsg = ME.message;
        checkLog(end+1) = struct('group',currentGroup,'message', ...
            ['FAILED: ' errMsg],'passed',false); %#ok<AGROW>
        checkCount = checkCount + 1;
        fprintf('[FAIL] %s\n       %s\n', currentGroup, errMsg);
    end
    if passed
        fprintf('[PASS] %s  (%d checks, %.3f s)\n', currentGroup, ...
            checkCount-before, toc(groupTimer));
    end
    groupResults(end+1) = struct('name',currentGroup,'passed',passed, ...
        'checks',checkCount-before,'duration_s',toc(groupTimer),'error',errMsg); %#ok<AGROW>
end

report = struct();
report.tool = 'radar_layout_simulator tests/run_all_tests.m';
report.generatedAt = datestr(now,'yyyy-mm-dd HH:MM:SS');
report.matlabVersion = version;
report.matlabRelease = version('-release');
report.passed = all([groupResults.passed]);
report.totalGroups = numel(groupResults);
report.passedGroups = nnz([groupResults.passed]);
report.failedGroups = report.totalGroups - report.passedGroups;
report.totalChecks = checkCount;
report.duration_s = toc(tAll);
report.groups = groupResults;
report.checks = checkLog;

if writeReport
    outDir = fullfile(rootDir,'output');
    if ~exist(outDir,'dir'), mkdir(outDir); end
    writeUtf8(fullfile(outDir,'test_report.json'), jsonencode(report,'PrettyPrint',true));
    writeUtf8(fullfile(rootDir,'docs','test_report.md'), makeMarkdown(report));
end

fprintf('\n===== 测试汇总: %d/%d 组通过, %d 项检查, %.2f s =====\n', ...
    report.passedGroups, report.totalGroups, report.totalChecks, report.duration_s);
if ~report.passed
    error('radar:TestsFailed', '有 %d 组测试失败，详见 output/test_report.json。', ...
        report.failedGroups);
end
if nargout == 0
    clear report;
end

%% ======================== 组 1：封装几何 ================================
    function test_package_geometry()
        P = radar.defaultParams();

        % 1) 平行并排：100 mm 中心距 - 2*(15/2) = 85 mm
        a = struct('x',-50,'y',0,'yaw',0);
        b = struct('x', 50,'y',0,'yaw',0);
        expect(abs(radar.rectGap(a,b,P) - 85) < 1e-9, '平行并排间隙应为 85 mm');
        rep = radar.validateLayout(a,b,P);
        expect(rep.valid && ~rep.collision && rep.meetsGap, '平行并排 85 mm 应合法');
        expect(all(~rep.outOfBoard), '并排合法布局不应越出底板');

        % 2) 前后排列：中心 y=-250/250，两 44 mm 长边封装间隙=500-44=456 mm
        P = radar.defaultParams();
        a = struct('x',0,'y',-250,'yaw',0);
        b = struct('x',0,'y', 250,'yaw',0);
        expect(abs(radar.rectGap(a,b,P) - 456) < 1e-9, '前后排列间隙应为 500-44=456 mm');
        expect(radar.validateLayout(a,b,P).valid, '前后排列 456 mm 应合法且仍在默认底板内');

        % 3) 交叉旋转 90°：A(x±7.5,y±22)，B 中心(20,200),yaw=90
        %    B 占据 x∈[-2,42], y∈[192.5,207.5]；最小竖直间隙 192.5-22=170.5 mm。
        P = radar.defaultParams();
        a = struct('x',0,'y',0,'yaw',0);
        b = struct('x',20,'y',200,'yaw',90);
        expect(abs(radar.rectGap(a,b,P) - 170.5) < 1e-9, '交叉旋转间隙应为 170.5 mm');
        expect(~radar.satIntersect(radar.rectVertices(a,P),radar.rectVertices(b,P)), ...
            '交叉旋转但未接触时 SAT 应为不相交');
        rep = radar.validateLayout(a,b,P);
        expect(rep.valid && rep.withinBoard, '交叉旋转用例应满足约束');

        % 4) 碰撞与“恰好接触也算碰撞/不可安装”
        P = radar.defaultParams();
        a = struct('x',0,'y',0,'yaw',0);
        b = struct('x',0,'y',20,'yaw',0);
        expect(radar.satIntersect(radar.rectVertices(a,P),radar.rectVertices(b,P)), ...
            '明显重叠的两个封装 SAT 应判相交');
        rep = radar.validateLayout(a,b,P);
        expect(rep.collision && rep.gap_mm == 0 && ~rep.valid, '重叠封装应碰撞且不可用');
        a = struct('x',-7.5,'y',0,'yaw',0);
        b = struct('x', 7.5,'y',0,'yaw',0); % 宽度15：恰好贴边，间隙0
        rep = radar.validateLayout(a,b,P);
        expect(rep.collision && rep.gap_mm == 0 && ~rep.valid, ...
            '两矩形恰好接触时也应判为碰撞/不可安装');

        % 5) 最小间隙阈值：gap=5 可接受，gap=4.9 不可接受
        P = radar.defaultParams();
        P.radar1 = struct('x',-10,'y',0,'yaw',0);
        P.radar2 = struct('x', 10,'y',0,'yaw',0);
        rep = radar.validateLayout(P.radar1,P.radar2,P);
        expect(abs(rep.gap_mm - 5) < 1e-9 && rep.meetsGap && rep.valid, ...
            '间隙恰为 5 mm 应满足含边界的 minGap=5 mm');
        P.radar1.x = -9.95; P.radar2.x = 9.95;
        rep = radar.validateLayout(P.radar1,P.radar2,P);
        expect(abs(rep.gap_mm - 4.9) < 1e-8 && ~rep.collision && ~rep.meetsGap && ~rep.valid, ...
            '间隙 4.9 mm：无碰撞但小于 5 mm，应不合法');

        % 6) 任务书初值：44x15 mm 官方封装下精确间隙 258.280699909994 mm
        P = radar.defaultParams();
        rep = radar.validateLayout(P.radar1,P.radar2,P);
        expect(rep.valid && abs(rep.gap_mm - 258.280699909994) < 1e-8, ...
            '初始布局应合法，精确间隙应为 258.280699909994 mm');
        expect(rep.gap_mm > P.minGap_mm && P.minGap_mm == 5, '默认最小间隙应为 5 mm');

        % 7) 底板越界：yaw=0 宽15，x=345 => 右边 352.5，越界 2.5 mm
        P = radar.defaultParams();
        a = struct('x',345,'y',0,'yaw',0);
        b = P.radar2;
        rep = radar.validateLayout(a,b,P);
        expect(rep.outOfBoard(1) && ~rep.outOfBoard(2) && ~rep.withinBoard, ...
            '雷达1越出底板时 outOfBoard(1) 应为 true');
        expect(abs(rep.boardViolation_mm(1) - 2.5) < 1e-8 && ~rep.valid, ...
            '底板 x=350、封装右边352.5 的越界量应为 2.5 mm');
        % 旋转情况下的越界同样由四顶点检查发现
        P = radar.defaultParams();
        P.boardX_mm = [-15 15]; P.boardY_mm = [-100 100];
        a = struct('x',0,'y',0,'yaw',45);  % x 半宽 = 22*sin45 + 7.5*cos45 = 20.86 > 15
        rep = radar.validateLayout(a,P.radar2,P);
        expect(rep.outOfBoard(1) && rep.boardViolation_mm(1) > 5, ...
            '旋转封装越界应由旋转后的顶点检出，而不是只看中心');
        P = radar.defaultParams();

        % 8) 偏航角范围（合法数值但不在允许区间）
        P.yawRange_deg = [-60 60];
        a = P.radar1; a.yaw = -75;
        rep = radar.validateLayout(a,P.radar2,P);
        expect(~rep.yawInRange(1) && ~rep.anglesOk && ~rep.valid, ...
            '超出 yawRange_deg 的角度应导致布局不合法');
        expect(abs(rep.yawMargin_deg(1) - (-15)) < 1e-9, 'yaw 越界量应为 -15 deg');
        P = radar.defaultParams();

        % 9) 间隙不是中心距：初值中心距300 mm，但旋转矩形真实欧氏间隙258.28 mm。
        rep = radar.validateLayout(P.radar1,P.radar2,P);
        centerDist = hypot(P.radar2.x-P.radar1.x,P.radar2.y-P.radar1.y);
        expect(abs(centerDist-300)<1e-9 && abs(rep.gap_mm-258.280699909994)<1e-8 && ...
            abs(centerDist-rep.gap_mm)>40, ...
            '封装间隙应为旋转矩形真实最短距离，不能用中心距代替');

        % 10) 参数非法输入
        bad = radar.defaultParams(); bad.packageLength_mm = -1;
        hit = false;
        try, radar.validateParams(bad); catch, hit = true; end
        expect(hit, '负封装长度应被 validateParams 拒绝');
        bad = P; bad.maxRange_mm = 100; bad.minRange_mm = 200;
        hit = false;
        try, radar.validateParams(bad); catch, hit = true; end
        expect(hit, 'minRange >= maxRange 应被 validateParams 拒绝');
    end

%% ======================== 组 2：坐标转换 ================================
    function test_coordinates()
        P = radar.defaultParams();
        expect(norm(radar.rotateYaw(0) - eye(2)) < 1e-15, 'yaw=0 旋转矩阵应为单位阵');
        R90 = radar.rotateYaw(90);
        expect(norm(R90*[0;1] - [1;0]) < 1e-12, 'yaw=+90° 时局部正前方向应映到全局 +X（右）');
        expect(norm(R90*[1;0] - [0;-1]) < 1e-12, 'yaw=+90° 时局部 +x（右）应映到全局 -Y');

        % 探测原点 = 几何中心 + R*[0; L/2]，L=44 => 偏移 22 mm
        G1 = radar.poseToGeometry(P.radar1,P);
        expectedOffset1 = [-22*cosd(45); 22*cosd(45)]; % R(-45)*[0;22]
        % 直接复用 R 定义核对前端偏移，不调用 localToGlobal 以免自证。
        R1 = [cosd(-45) sind(-45); -sind(-45) cosd(-45)];
        expectedOrigin1 = [-150;0] + R1*[0;22];
        expect(norm(G1.origin_mm - expectedOrigin1) < 1e-10, ...
            '雷达1前端中心应为 (-165.556, 15.556) mm 附近');
        expect(norm(expectedOrigin1 - expectedOffset1 - [-150;0]) < 1e-10, ...
            '前端偏移量为 22 mm，沿 yaw=-45° 的局部 +y');
        G2 = radar.poseToGeometry(P.radar2,P);
        expect(norm(G2.origin_mm - ([150;0] + radar.rotateYaw(45)*[0;22])) < 1e-12, ...
            '雷达2前端中心应由相同公式给出');
        expect(norm(radar.localToGlobal([0;0],P.radar1,P) - G1.origin_mm) < 1e-12, ...
            '局部原点 (0,0) 转到全局必须等于前端探测原点');

        % 已知平移 + yaw=0：中心(10,20) 前端(10,42)，局部(100,1000)->(110,1042)
        p = struct('x',10,'y',20,'yaw',0);
        gPt = radar.localToGlobal([100;1000],p,P);
        expect(norm(gPt - [110;1042]) < 1e-10, 'yaw=0 平移已知点转换错误');
        l = radar.globalToLocal([110;1042],p,P);
        expect(norm(l - [100;1000]) < 1e-10, 'yaw=0 已知全局点反算错误');

        % 已知 yaw=+90：中心(0,0), 前端(22,0); 局部(10,100)->R*[10;100]+O=[122;-10]
        p = struct('x',0,'y',0,'yaw',90);
        gPt = radar.localToGlobal([10;100],p,P);
        expect(norm(gPt - [122;-10]) < 1e-10, 'yaw=+90° 已知点转换错误');
        expect(norm(radar.globalToLocal(gPt,p,P) - [10;100]) < 1e-10, ...
            'yaw=+90° 已知点反算错误');

        % 正反转换误差：多角度、多局部点往返
        yaws = [-180 -135 -90 -45 -17 0 17 45 90 135 179];
        locals = [0 0; 100 200; -500 1000; 1234.5 4321.0; -2000 500];
        maxRoundTrip = 0;
        for yaw = yaws
            p = struct('x',-123.4,'y',56.7,'yaw',yaw);
            Gp = radar.localToGlobal(locals,p,P);
            back = radar.globalToLocal(Gp,p,P);
            maxRoundTrip = max(maxRoundTrip, max(hypot(back(:,1)-locals(:,1), back(:,2)-locals(:,2))));
        end
        expect(maxRoundTrip < 1e-8, '多角度正反转换最大误差应小于 1e-8 mm');
        fprintf('       坐标正反转换最大误差 = %.3e mm\n', maxRoundTrip);

        % 双雷达同时探测同一全局目标时，两个局部读数回算的全局坐标一致
        T = [0;3000];
        [in1,info1] = radar.coveragePoint(T,P.radar1,P);
        [in2,info2] = radar.coveragePoint(T,P.radar2,P);
        expect(in1 && in2, '示例目标 (0,3000) 应位于双雷达重叠区');
        gEst1 = radar.localToGlobal(info1.local_mm,P.radar1,P);
        gEst2 = radar.localToGlobal(info2.local_mm,P.radar2,P);
        err1 = norm(gEst1 - T); err2 = norm(gEst2 - T); err12 = norm(gEst1 - gEst2);
        expect(err1 < 1e-9 && err2 < 1e-9 && err12 < 1e-9, ...
            '双雷达局部坐标回算的全局坐标应一致（残差 <1e-9 mm）');
        fprintf('       双雷达回算一致性残差 = %.3e mm\n', max(err12,0));

        % 协议符号适配：默认 x/y 正向与模型一致；实测镜像只需翻转 xSign
        expect(norm(radar.protocolToLocal([100;1000],P) - [100;1000]) < 1e-12, ...
            '默认协议适配应为恒等映射');
        Pm = P; Pm.protocol.xSign = -1; Pm.protocol.ySign = 1;
        raw = [100;1000];
        local = radar.protocolToLocal(raw,Pm);
        expect(norm(local - [-100;1000]) < 1e-12, 'xSign=-1 应镜像 X 而不改 Y');
        gMir = radar.localToGlobal(local,P.radar1,Pm);
        expect(norm(gMir - radar.localToGlobal([-100;1000],P.radar1,P)) < 1e-12, ...
            '协议标定后的局部坐标应统一进入后续全局转换');

        % 云台方位角
        expect(abs(radar.gimbalBearing([100;100],P) - 45) < 1e-12, '目标(100,100)方位角应为+45°');
        expect(abs(radar.gimbalBearing([-100;100],P) + 45) < 1e-12, '目标(-100,100)方位角应为-45°');
        expect(abs(radar.gimbalBearing([0;500],P)) < 1e-12, '正前方方位角应为0°');
        expect(abs(radar.gimbalBearing([0;-500],P) - 180) < 1e-12, '正后方方位角应为180°');
        Pc = P; Pc.gimbal_mm = [100;200];
        expect(abs(radar.gimbalBearing([200;200],Pc) - 90) < 1e-12, ...
            '云台中心可配置，方位角应相对该中心计算');
    end

%% ======================== 组 3：探测与覆盖 ==============================
    function test_coverage()
        P = radar.defaultParams();
        P.radar1 = struct('x',0,'y',0,'yaw',0);
        % 单雷达，44mm封装前端原点 O=(0,22)，min=200，max=6000，FOV=120°
        G = radar.poseToGeometry(P.radar1,P);
        expect(norm(G.origin_mm - [0;22]) < 1e-12, '测试用单雷达前端原点应为 (0,22)');

        [in,info] = radar.coveragePoint([0;1022],P.radar1,P); % local=(0,1000)
        expect(in && abs(info.range_mm-1000) < 1e-9 && abs(info.angle_deg) < 1e-9, ...
            '正前方 local(0,1000) 应在范围内，角度 0°');
        expect(abs(info.local_mm(2)-1000) < 1e-9, ...
            '全局(0,1022)应相对前端原点(0,22)得到局部 y=1000，而非相对封装中心');
        [in,info] = radar.coveragePoint([0;222],P.radar1,P); % local=(0,200)
        expect(in && abs(info.range_mm-200) < 1e-9, '最小距离边界 local y=200 应视为在范围内');
        [in,info] = radar.coveragePoint([0;221.9],P.radar1,P);
        expect(~in && info.range_mm < 200, '最小探测距离以内（199.9mm）应不在范围内');
        [in,info] = radar.coveragePoint([0;6022],P.radar1,P); % local=(0,6000)
        expect(in && abs(info.range_mm-6000) < 1e-9, '最大距离边界 local y=6000 应视为在范围内');
        [in,info] = radar.coveragePoint([0;6022.1],P.radar1,P);
        expect(~in && info.range_mm > 6000, '最大探测距离以外 0.1mm 应不在范围内');

        % 水平视场 ±60° 边界（局部角度 atan2(x,y)）
        r = 1000;
        pOn = r*[sind(60);cosd(60)];
        [in,info] = radar.coveragePoint(G.origin_mm + pOn,P.radar1,P);
        expect(in && abs(info.angle_deg-60) < 1e-8, '水平视场 +60° 边界应视为覆盖');
        pOn = r*[sind(-60);cosd(-60)];
        [in,info] = radar.coveragePoint(G.origin_mm + pOn,P.radar1,P);
        expect(in && abs(info.angle_deg+60) < 1e-8, '水平视场 -60° 边界应视为覆盖');
        pOut = r*[sind(60.01);cosd(60.01)];
        [in,info] = radar.coveragePoint(G.origin_mm + pOut,P.radar1,P);
        expect(~in && abs(info.angle_deg-60.01) < 1e-8, '超出 +60° 0.01° 应不覆盖');
        pOut = r*[sind(-60.01);cosd(-60.01)];
        [in,info] = radar.coveragePoint(G.origin_mm + pOut,P.radar1,P);
        expect(~in && abs(info.angle_deg+60.01) < 1e-8, '超出 -60° 0.01° 应不覆盖');

        [in,info] = radar.coveragePoint(G.origin_mm + [100;1000],P.radar1,P);
        expect(in && info.angle_deg > 0 && abs(info.angle_deg-atan2d(100,1000)) < 1e-9, ...
            '局部 x 为正时角度应为正（右侧），且等于 atan2d(x,y)');
        [in,info] = radar.coveragePoint([0;-300],P.radar1,P); % O下方500，正后
        expect(~in && abs(abs(info.angle_deg)-180) < 1e-9, '位于雷达正后方（角度180°）不应覆盖');

        % 安装朝向与视场独立：雷达2旋转，局部读数随之变化，但几何公式不变
        P = radar.defaultParams();
        [i1,inf1] = radar.coveragePoint([0;3000],P.radar1,P);
        [i2,inf2] = radar.coveragePoint([0;3000],P.radar2,P);
        expect(i1 && i2, '初始布局 (0,3000) 应为双雷达重叠点');
        expect(abs(inf1.angle_deg) > 45 && inf1.angle_deg > 0, ...
            '重叠点在雷达1局部系应有正角度，说明安装方向与视场角已区分');
        [i1,~] = radar.coveragePoint([0;0],P.radar1,P);
        [i2,~] = radar.coveragePoint([0;0],P.radar2,P);
        expect(~i1 && ~i2, '初始布局原点 (0,0) 应位于双雷达均无法覆盖的盲区');

        % 面积统计：显式 ROI、守恒关系与“绘图视野不改变面积”
        P = radar.defaultParams();
        [s,grid] = radar.coverageStats(P,P.radar1,P.radar2,P.gridStep_mm);
        roiExpected = diff(P.roiX_mm)*diff(P.roiY_mm);
        expect(abs(s.roiArea_mm2-roiExpected) < 1e-6, 'ROI 面积应等于 X跨度*Y跨度=40,000,000 mm²');
        expect(abs(s.roiArea_m2-40) < 1e-12, 'v3 默认 ROI 面积应为 40 m²（8000×5000 mm）');
        expect(abs(s.coveredArea_mm2+s.blindArea_mm2-s.roiArea_mm2) < 1e-6, ...
            '并集面积+盲区面积应等于 ROI 面积（不重不漏）');
        expect(abs(s.radar1Area_mm2+s.radar2Area_mm2-s.coveredArea_mm2-s.overlapArea_mm2) < 1e-6, ...
            '两个单雷达面积之和应等于并集+重叠');
        expect(s.overlapArea_mm2 <= min(s.radar1Area_mm2,s.radar2Area_mm2)+1, '重叠面积不能超过任一单雷达面积');
        expect(abs(s.coverageRatio+s.blindRatio-1) < 1e-12, '覆盖率与盲区率之和应为1');
        expect(abs(s.overlapOverCoverage-s.overlapArea_mm2/s.coveredArea_mm2) < 1e-12, ...
            '重叠/总覆盖应等于 overlapArea/coveredArea');
        expect(s.overlapOverCoverage < 1 && s.overlapOverCoverage >= 0, ...
            '重叠占总覆盖的比例应在 [0,1)');
        expect(all(grid.blind(:) == (~grid.covered(:))), '栅格盲区掩码应恰为并集的逻辑非');
        expect(nnz(grid.overlap) == nnz(grid.cov1 & grid.cov2), 'overlap 应恰为 cov1&cov2');
        expect(nnz(grid.category==3) == nnz(grid.overlap), '分类图绿色像素数应等于重叠掩码数');
        expect(issorted(grid.xEdges) && issorted(grid.yEdges) && ...
            grid.xEdges(1)==P.roiX_mm(1) && grid.xEdges(end)==P.roiX_mm(2), ...
            '统计栅格边界必须严格等于 ROI 边界');
        Pv = P; Pv.viewX_mm = [-9000 9000]; Pv.viewY_mm = [-5000 9000];
        sv = radar.coverageStats(Pv,P.radar1,P.radar2,P.gridStep_mm);
        expect(abs(sv.coveredArea_mm2-s.coveredArea_mm2) < 1e-9 && ...
            abs(sv.blindArea_mm2-s.blindArea_mm2) < 1e-9, ...
            '仅改变绘图视野不得改变覆盖率/盲区面积统计');

        % 默认初始布局数值基线（20 mm 栅格）
        expect(abs(s.coverageRatio-0.9909) < 1e-10, '初始布局覆盖率数值基线应一致（v3 ROI）');
        expect(abs(s.blindArea_m2-0.3640) < 1e-9, '初始布局盲区面积基线应为 0.3640 m²（v3 ROI）');
        expect(abs(s.overlapArea_m2-5.1088) < 1e-9, '初始布局重叠面积基线应为 5.1088 m²（v3 ROI）');
        expect(s.roiArea_m2 == 40, '默认 ROI 应恰为 40 m²');

        % 单雷达解析面积对照：1500 mm/200 mm/120° 全扇区完全位于 ROI 内
        P = radar.defaultParams();
        P.gridStep_mm = 10;
        P.maxRange_mm = 1500;
        P.radar1 = struct('x',0,'y',2978,'yaw',0);   % 前端 O=(0,3000)，L/2=22
        P.radar2 = struct('x',-10000,'y',-10000,'yaw',0); % ROI 内贡献为0
        sAna = radar.coverageStats(P,P.radar1,P.radar2,P.gridStep_mm);
        exactArea = (P.fov_deg/360)*pi*(P.maxRange_mm^2-P.minRange_mm^2);
        relErr = abs(sAna.radar1Area_mm2-exactArea)/exactArea;
        expect(relErr < 0.002, sprintf('解析环形扇区面积相对误差应 <0.2%%（实际 %.4f%%）',relErr*100));
        expect(sAna.radar2Area_mm2 == 0, '远离 ROI 的雷达贡献面积应为 0');
        fprintf('       解析环形扇区面积 = %.2f mm²；10 mm 栅格估计 = %.2f mm²；相对误差 %.4f%%\n', ...
            exactArea,sAna.radar1Area_mm2,relErr*100);

        % 栅格收敛性（初始布局，10 mm vs 20 mm）
        P = radar.defaultParams();
        s20 = radar.coverageStats(P,P.radar1,P.radar2,20);
        s10 = radar.coverageStats(P,P.radar1,P.radar2,10);
        relCov = abs(s10.coveredArea_mm2-s20.coveredArea_mm2)/s20.coveredArea_mm2;
        relOverlap = abs(s10.overlapArea_mm2-s20.overlapArea_mm2)/s20.overlapArea_mm2;
        expect(relCov < 5e-4 && relOverlap < 5e-4, ...
            '栅格由20mm加密到10mm时覆盖/重叠面积相对变化应 <0.05%');
        fprintf('       栅格收敛：覆盖面积相对变化 %.3e，重叠面积相对变化 %.3e\n',relCov,relOverlap);

        % 评分函数严格按三项加权，重叠只计优先区
        P = radar.defaultParams();
        w = P.weights;
        expectedScore = w.coverage*s.coverageRatio - w.blind*s.blindRatio + ...
                        w.usefulOverlap*s.usefulOverlapRatio;
        expect(abs(radar.scoreLayout(s,P)-expectedScore) < 1e-12, ...
            '评分函数必须严格等于 w1*CoverageRatio-w2*BlindRatio+w3*UsefulOverlapRatio');
        disp('       注意：在稳健跟踪走廊内的重叠冗余才通过 usefulOverlapRatio 计入分数。');
    end

%% ======================== 组 4：布局优化 ================================
    function test_optimizer()
        P = radar.defaultParams();
        % 使用与交付/README 完全一致的 defaultParams，不在这里放宽搜索预算。
        r = radar.optimizeLayout(P);
        s = r.bestStats; rep = r.bestReport;
        expect(rep.valid && ~rep.collision && rep.withinBoard, ...
            '优化器返回的最优布局必须满足碰撞/间隙/底板约束');
        expect(rep.gap_mm >= P.minGap_mm - 1e-7, '最优布局间隙必须 >= 5 mm');
        expect(r.bestScore >= r.initialScore, '最优评分不得低于初始评分的基线');
        expect(r.scoreImprovement > 0.04, '默认问题下优化应有实质评分提升');
        expect(s.coverageRatio > 0.95 && s.usefulOverlapRatio > 0.50, ...
            '最优布局应同时有较高 ROI 覆盖和有用的走廊重叠');
        sCheck = radar.coverageStats(P,r.bestPose1,r.bestPose2,P.gridStep_mm);
        expect(abs(radar.scoreLayout(sCheck,P)-r.bestScore) < 1e-12, ...
            '优化报告评分必须与在最终栅格上重算的评分一致');
        expect(abs(sCheck.coveredArea_mm2-s.coveredArea_mm2) < 1e-6, ...
            '优化报告的最优覆盖面积必须可复算');
        expect(r.feasibleCoarse > 1000 && r.coarseCandidates > 8000, ...
            '外展/内聚对称粗搜应实际遍历大量候选并过滤出可行集');
        expect(rep.gapMargin_mm > 0 && rep.gap_mm ~= P.minGap_mm, ...
            '默认最优解应有正的间隙余量，而不是仅刚好等于阈值');
        expect(all(rep.boardMargin_mm >= P.search.minBoardMargin_mm - 1e-7), ...
            '默认最优布局应满足优化器的>=5 mm底板装配余量偏好');
        expect(r.bestPose1.x < 0 && r.bestPose2.x > 0 && r.bestPose1.yaw > 0 && ...
            r.bestPose2.yaw < 0, 'v2 小封装场景应找到左右向内聚焦的对称解');
        expect(abs(r.bestScore-0.728371333333) < 1e-10 && ...
            abs(r.initialScore-0.684083333333) < 1e-10, ...
            '默认优化评分/初始评分应符合 v3 数值基线（44×15mm + 8000×5000 ROI）');
        % v3：ROI 尺寸优化须回到默认稳定解，且不得通过缩小ROI规避质量约束。
        roi = radar.optimizeROI(P,r.bestPose1,r.bestPose2);
        expect(isequal(roi.roiX_mm,P.roiX_mm) && isequal(roi.roiY_mm,P.roiY_mm) && ...
            abs(roi.roiArea_m2-40)<1e-9, ...
            '对推荐布局的ROI优化应回到v3默认稳定解8000×5000mm/40m²');
        expect(abs(roi.coverageRatio-r.bestStats.coverageRatio)<1e-12 && ...
            abs(roi.coveredArea_m2-r.bestStats.coveredArea_m2)<1e-9 && ...
            roi.coverageRatio >= P.roiSearch.minCoverageRatio && ...
            roi.feasibleCount > 0 && roi.candidatesEvaluated > 500, ...
            'ROI优化候选应满足>=98.5%覆盖质量，结果可被coverageStats复算');
        expect(roi.roiX_mm(1) <= P.priorityX_mm(1) && ...
            roi.roiX_mm(2) >= P.priorityX_mm(2) && ...
            roi.roiY_mm(1) <= P.priorityY_mm(1) && ...
            roi.roiY_mm(2) >= P.priorityY_mm(2), ...
            '优化ROI必须完整包含优先目标走廊，不能靠裁掉核心区域刷高比例');
        fprintf('       推荐 R1=(%.3f, %.3f, %.3f°), R2=(%.3f, %.3f, %.3f°)\n', ...
            r.bestPose1.x,r.bestPose1.y,r.bestPose1.yaw,r.bestPose2.x,r.bestPose2.y,r.bestPose2.yaw);
        fprintf('       推荐 gap=%.4f mm, cov=%.4f, blind=%.4f, ov/cov=%.4f, useful=%.4f, score=%.6f（初值 %.6f）\n', ...
            rep.gap_mm,s.coverageRatio,s.blindRatio,s.overlapOverCoverage, ...
            s.usefulOverlapRatio,r.bestScore,r.initialScore);
        fprintf('       搜索：%d 候选，%d 可行，评估 %d 次，%.2f s\n', ...
            r.coarseCandidates,r.feasibleCoarse,r.evaluations,r.elapsed_s);
    end

%% ======================== 组 5：LD2450 官方串口协议 =====================
    function test_ld2450_protocol()
        C = ld2450.constants();
        expect(C.frameBytes==30 && C.maxTargets==3 && C.baud==256000 && ...
            C.stopBits==1 && strcmpi(C.speedUnit,'cm/s'), ...
            '官方常量应为30字节/3目标/256000 8N1/速度cm/s');
        expect(isequal(C.header,uint8([hex2dec('AA') hex2dec('FF') hex2dec('03') 0])) && ...
            isequal(C.footer,uint8([hex2dec('55') hex2dec('CC')])), ...
            '上报帧头/帧尾应为 AA FF 03 00 / 55 CC');

        % 官方 V1.03 文档第14页示例原始字节（无CRC/校验和）
        officialHex = ['AA FF 03 00 0E 03 B1 86 10 00 40 01 ' ...
            '00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 55 CC'];
        official = sscanf(officialHex,'%2x').';
        expect(numel(official)==30, '官方示例帧应恰好30字节');
        d = ld2450.decodeReportFrame(official);
        t = d.targets(1);
        expect(d.valid && d.targetCount==1 && t.x_mm==-782 && t.y_mm==1713 && ...
            t.speed_cm_s==-16 && t.distance_resolution_mm==320, ...
            '官方示例应解码为 x=-782,y=1713,speed=-16cm/s,res=320mm');
        expect(~d.slots(2).present && ~d.slots(3).present, ...
            '官方示例目标2/3全零槽应判为不存在');
        enc = ld2450.encodeReportFrame(t);
        expect(isequal(uint8(enc(:).'),uint8(official(:).')), ...
            '重编码官方目标必须逐字节还原官方示例帧');

        % 符号位编码不是补码：raw>=0x8000为正，raw<0x8000为负
        vals = [0 1 32767 -1 -32767 -782 1713];
        raw = ld2450.encodeSigned(vals);
        expect(isequal(double(raw),[32768 32769 65535 1 32767 782 34481]), ...
            '符号位编码原始字应符合官方规则');
        expect(isequal(ld2450.decodeSigned(raw),vals), ...
            'LD2450符号位编码/解码应可逆');
        expect(ld2450.decodeSigned(32768)==0 && ld2450.decodeSigned(0)==0, ...
            'raw=0x8000与0都应解码为0（0x0000只用于缺失槽）');

        % 多目标与负坐标、负速度、非零距离分辨率；中间缺失槽必须保持全零。
        t1 = struct('x_mm',-782,'y_mm',1713,'speed_cm_s',-16,'distance_resolution_mm',320);
        t2 = struct('x_mm', 782,'y_mm',1713,'speed_cm_s', 16,'distance_resolution_mm',320);
        t3 = struct('x_mm',-4860,'y_mm',7560,'speed_cm_s',-120,'distance_resolution_mm',640);
        f3 = ld2450.encodeReportFrame([t1 t2 t3]);
        d3 = ld2450.decodeReportFrame(f3);
        expect(numel(f3)==30 && d3.targetCount==3 && ...
            d3.targets(2).x_mm==782 && d3.targets(2).speed_cm_s==16 && ...
            d3.targets(3).x_mm==-4860 && d3.targets(3).y_mm==7560 && ...
            d3.targets(3).speed_cm_s==-120 && d3.targets(3).distance_resolution_mm==640, ...
            '三目标整帧应保持小端/正负号/速度/分辨率语义');
        fGap = ld2450.encodeReportFrame({t1,[],t3});
        dGap = ld2450.decodeReportFrame(fGap);
        expect(all(fGap(13:20)==0) && dGap.targetCount==2 && ...
            ~dGap.slots(2).present && dGap.targets(2).x_mm==-4860, ...
            '中间缺失目标槽必须编码为全零且解码跳过');
        expect(isequal(ld2450.encodeReportFrame(t1),ld2450.encodeReportFrame({t1})), ...
            '单目标struct与cell输入编码结果应一致');
        expect(isequal(ld2450.encodeReportFrame([]),uint8([ld2450.constants().header, ...
            zeros(1,24,'uint8'),ld2450.constants().footer])), ...
            '无目标帧应为24个零载荷');

        % 非法输入与范围边界
        hit = false; try, ld2450.encodeSigned(32768); catch, hit = true; end
        expect(hit, '超过15位幅值上限的符号位编码应被拒绝');
        hit = false; try, ld2450.encodeSigned(-32768); catch, hit = true; end
        expect(hit, '低于-32767的符号位编码应被拒绝');
        hit = false; try, ld2450.encodeReportFrame([t1 t2 t3 t1]); catch, hit = true; end
        expect(hit, '标准帧超过3个目标应被拒绝');
        badFrame = official; badFrame(30) = uint8(0);
        hit = false; try, ld2450.decodeReportFrame(badFrame); catch, hit = true; end
        expect(hit, '错误帧尾55 CC应被解码器拒绝');

        % 流式解析：垃圾前缀、跨chunk帧头、多帧拼接
        p = ld2450.StreamParser();
        fr = p.push(uint8([0 1 2, official(1:7)]));
        expect(isempty(fr) && p.BufferedBytes==7 && p.BytesDiscarded==3, ...
            '流式解析器应保留7字节残帧并丢弃3字节垃圾');
        fr = p.push(official(8:end));
        expect(numel(fr)==1 && p.FramesDecoded==1 && p.BufferedBytes==0 && ...
            fr(1).targets(1).x_mm==-782, ...
            '分片到达的官方帧应在补齐后解码');
        p.reset();
        fr = p.push([official f3]);
        expect(numel(fr)==2 && p.FramesDecoded==2, '一个chunk内的两帧应全部解码');
        % 坏帧尾后重新同步到下一有效帧：应丢弃坏帧、不吐出错误目标，下一帧正常
        bad = official; bad(end)=uint8(0);
        fr = p.push([bad f3]);
        expect(numel(fr)==1 && p.InvalidFrames==1 && p.Resyncs==1 && ...
            fr(1).targetCount==3 && p.FramesDecoded==3, ...
            '坏帧尾应重新同步到下一帧头，坏帧不得进入目标列表');
        % 仅含部分帧头前缀的垃圾：保留可能的前缀，不误吐帧
        p2 = ld2450.StreamParser();
        fr = p2.push(uint8([9 8 7 170 255]));
        expect(isempty(fr) && p2.BufferedBytes==2 && p2.BytesDiscarded==3, ...
            'chunk末尾部分帧头前缀应跨chunk保留');
        fr = p2.push(uint8([3 0, zeros(1,24), 85, 204]));
        expect(numel(fr)==1 && fr(1).targetCount==0, ...
            '跨chunk拼接的合法无目标帧应被解码');
    end

%% ======================== 组 6：云台与上下位机协议 ======================
    function test_gimbal_protocol()
        G = gimbal.defaultConfig();
        expect(G.servoTravel_deg==270 && G.centerTravel_deg==135 && ...
            isequal(G.bearingRange_deg,[-135 135]) && G.direction==1, ...
            '270°水平舵机默认中位135°/方位范围[-135,135]°');
        expect(double(gimbal.crc16ccitt('123456789'))==hex2dec('29B1'), ...
            'CRC-16/CCITT-FALSE 标准向量123456789应为0x29B1');

        % 方位->行程/行程->PWM 的已知映射
        m0 = gimbal.bearingToTravel(0,G);
        expect(abs(m0.servoTravel_deg-135)<1e-12 && abs(gimbal.travelToPwm(135,G)-1500)<1e-12, ...
            'bearing=0应映射中位135°、PWM1500us');
        m45 = gimbal.bearingToTravel(45,G);
        expect(abs(m45.servoTravel_deg-180)<1e-12 && abs(gimbal.travelToPwm(180,G)-1833.333333)<1e-6, ...
            'bearing=+45°应映射180°、PWM≈1833.33us');
        mm90 = gimbal.bearingToTravel(-90,G);
        expect(abs(mm90.servoTravel_deg-45)<1e-12 && abs(gimbal.travelToPwm(45,G)-833.333333)<1e-6, ...
            'bearing=-90°应映射45°、PWM≈833.33us');
        m135 = gimbal.bearingToTravel(135,G); mneg = gimbal.bearingToTravel(-135,G);
        expect(abs(m135.servoTravel_deg-270)<1e-12 && abs(mneg.servoTravel_deg)<1e-12, ...
            'bearing±135°应映射舵机端点270°/0°');
        msat = gimbal.bearingToTravel(170,G);
        expect(msat.saturated && abs(msat.servoTravel_deg-270)<1e-12, ...
            'bearing=170°超出270°舵机可覆盖方位，应饱和且置saturated');

        % 控制步：限速、序号、无目标保持
        [ctrl,cmd] = gimbal.controllerStep([],45,0.1,G);
        expect(cmd.valid && cmd.rateLimited && abs(cmd.servoTravel_deg-153)<1e-9 && ...
            cmd.pwm_us==1633 && cmd.sequence==0, ...
            '首步应向+45°目标限速移动18°至153°，PWM≈1633us');
        [ctrl,cmd] = gimbal.controllerStep(ctrl,45,0.1,G);
        expect(abs(cmd.servoTravel_deg-171)<1e-9 && cmd.sequence==1, ...
            '第二步继续限速至171°，序号递增');
        for kk = 1:8
            [ctrl,cmd] = gimbal.controllerStep(ctrl,45,0.1,G);
        end
        expect(abs(cmd.servoTravel_deg-180)<1e-9 && ~cmd.rateLimited, ...
            '限速步进最终应稳定在目标行程180°');
        travelBefore = ctrl.travel_deg; countBefore = ctrl.commandCount;
        [ctrl,cmdNo] = gimbal.controllerStep(ctrl,NaN,0.1,G);
        expect(~cmdNo.valid && abs(ctrl.travel_deg-travelBefore)<1e-12 && ...
            ctrl.commandCount==countBefore, ...
            '无有效目标时不得下发新命令，行程/序号保持');

        % 上下位机帧：固定向量、解码、CRC错误、长度错误
        panHex = 'A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C';
        pan = uint8(sscanf(panHex,'%2x').');
        panBuilt = gimbal.buildPanFrame(18000,350,true,1);
        expect(numel(panBuilt)==16 && isequal(panBuilt,pan), ...
            'SET_PAN(seq=1,180.00°,ttl=350ms)应逐字节匹配文档示例');
        pc = gimbal.decodePanCommand(panBuilt);
        expect(pc.seq==1 && abs(pc.servoTravel_deg-180)<1e-12 && pc.enable && pc.ttl_ms==350 && ...
            pc.flags==1 && pc.reserved==0, ...
            'SET_PAN载荷应为角度cdeg/使能flags/TTL/保留0，均可解码');
        ackHex = 'A5 5A 01 81 01 00 04 00 01 00 50 46 96 CB';
        ackBuilt = gimbal.buildAckFrame(1,1,0,18000);
        expect(numel(ackBuilt)==14 && isequal(ackBuilt,uint8(sscanf(ackHex,'%2x').')), ...
            'ACK(seq=1,ack_type=01,status=0,angle=180.00°)应匹配文档示例');
        ad = gimbal.decodeAckFrame(ackBuilt);
        expect(ad.ok && ad.seq==1 && ad.ackedType==1 && abs(ad.appliedTravel_deg-180)<1e-12, ...
            'ACK应回显序号/确认类型/成功状态/实际角度');
        stopHex = 'A5 5A 01 02 02 00 00 00 5B E2';
        stopBuilt = gimbal.buildStopFrame(2);
        expect(numel(stopBuilt)==10 && isequal(stopBuilt,uint8(sscanf(stopHex,'%2x').')), ...
            'STOP(seq=2)应匹配文档示例且无载荷');

        corrupted = panBuilt; corrupted(10) = bitxor(corrupted(10),uint8(1));
        hit=false; id='';
        try, gimbal.decodeFrame(corrupted); catch ME, hit=true; id=ME.identifier; end
        expect(hit && strcmp(id,'gimbal:BadCrc'), '修改载荷位而不改CRC必须报gimbal:BadCrc');
        hit=false; try, gimbal.decodeFrame([panBuilt uint8(0)]); catch, hit=true; end
        expect(hit, '尾随多余字节/长度不符应被严格拒绝');
        hit=false; try, gimbal.buildPanFrame(27001,350,true,1); catch, hit=true; end
        expect(hit, '超过27000(270.00°)的舵机行程命令应被拒绝');

        % 虚拟下位机：解帧、接受角度、返回ACK；STOP停用
        vs = gimbal.VirtualServo(G);
        ack = vs.applyFrame(panBuilt);
        ackD = gimbal.decodeAckFrame(ack);
        expect(abs(vs.Travel_deg-180)<1e-12 && vs.Enabled && vs.CommandsAccepted==1 && ...
            ackD.ok && abs(ackD.appliedTravel_deg-180)<1e-12, ...
            '虚拟舵机应应用180°行程并通过ACK回显');
        ackS = vs.applyFrame(stopBuilt);
        expect(~vs.Enabled && vs.StopReceived==1 && gimbal.decodeAckFrame(ackS).ok, ...
            'STOP应停用虚拟舵机并成功回ACK');

        % v3 可选物理串口发送器的无硬件回环后端：验证字节发送路径/计数/关闭
        ser = gimbal.SerialTransport('LOOPBACK',115200,true);
        expect(~ser.IsOpen && ser.Loopback && ser.Baud==115200, ...
            'SerialTransport 构造后默认未打开；回环后端可用于无硬件发送测试');
        ser.open();
        ser.send(panBuilt,1); ser.send(stopBuilt,2);
        expect(ser.IsOpen && ser.FramesSent==2 && ser.BytesSent==26 && ...
            isequal(ser.LoopbackFrames{1},panBuilt) && isequal(ser.LoopbackFrames{2},stopBuilt), ...
            '串口发送器应按原字节顺序写出PAN_SET/STOP并正确计数');
        expect(gimbal.decodeFrame(ser.LoopbackFrames{1}).type==1 && ...
            gimbal.decodeFrame(ser.LoopbackFrames{2}).type==2 && ser.LastSeq==2, ...
            '发送器记录的字节应仍可独立解码为合法协议帧');
        ser.close();
        sentAfterClose = false;
        try, ser.send(panBuilt,3); catch, sentAfterClose = true; end
        expect(~ser.IsOpen && sentAfterClose, ...
            '关闭串口后不得继续发送，必须抛gimbal:PortNotOpen');

        % v4.2: 真实串口打开后的DTR/RTS防锁死顺序（参考IMU调试器问题记录）。
        hs = gimbal.SerialTransport('COM_HANDSHAKE_TEST',115200,false);
        seqHs = hs.getOpenSequence();
        expect(hs.ReleaseDTR && hs.ReleaseRTS && hs.BootDelay_s==1.5 && ...
            isequal(seqHs,{'setDTR(false)','setRTS(false)', ...
            'flush(startup)','pause(1.500)','flush(after-boot)'}), ...
            '真实串口默认必须先DTR false、后RTS false，再flush/等待1.5s/flush');
        hsOff = gimbal.SerialTransport('COM_HANDSHAKE_TEST',115200,false, ...
            struct('releaseDTR',false,'releaseRTS',false,'bootDelay_s',0));
        seqOff = hsOff.getOpenSequence();
        expect(~hsOff.ReleaseDTR && ~hsOff.ReleaseRTS && hsOff.BootDelay_s==0 && ...
            isequal(seqOff,{'flush(startup)'}), ...
            '高级选项可关闭DTR/RTS释放和启动等待（默认安全档不受影响）');
        seqLoop = ser.getOpenSequence();
        expect(~isempty(strfind(seqLoop{1},'loopback')) && ...
            ~ser.DTRReleased && ~ser.RTSReleased, ...
            'Loopback不触碰真实DTR/RTS/硬件，不引入启动等待');
        invalidDelay = false;
        try
            gimbal.SerialTransport('COMX',115200,false,struct('bootDelay_s',-1));
        catch
            invalidDelay = true;
        end
        expect(invalidDelay, '启动等待非法负值应被拒绝');

        % v4.1: 串口检测不能盲取第一个COM。COM11实际USB串口必须优先于COM1/COM2虚拟口。
        pnp = struct('Port',{'COM1','COM2','COM11'}, ...
            'FriendlyName',{'ELTIMA Virtual Serial Port (COM1->COM2)', ...
                            'ELTIMA Virtual Serial Port (COM2->COM1)', ...
                            'USB-SERIAL CH340 (COM11)'}, ...
            'InstanceId',{'VSBC\DEVICES\0000','VSBC\DEVICES\0001','USB\VID_1A86&PID_7523'}, ...
            'Status',{'OK','OK','OK'});
        rr = gimbal.rankSerialPorts({'COM1','COM2','COM11'},pnp,{'COM1','COM2','COM11'});
        expect(strcmp(rr(1).port,'COM11') && strcmp(rr(1).classification,'usb') && ...
            rr(1).score > rr(end).score && strcmp(rr(end).classification,'virtual'), ...
            '识别到USB-SERIAL(CH340)时COM11必须排在ELTIMA虚拟COM1/COM2之前');
        rrUnknown = gimbal.rankSerialPorts({'COM1','COM2','COM11'},pnp(1:2), ...
            {'COM1','COM2','COM11'});
        expect(strcmp(rrUnknown(1).port,'COM11') && ...
            strcmp(rrUnknown(1).classification,'unknown') && ...
            rrUnknown(1).score > rrUnknown(2).score, ...
            'PnP缺少COM11名称时仍按可用实际串口优先，不因COM1是第一个而误选');
        rrNum = gimbal.rankSerialPorts({'COM2','COM10','COM1'},[],{'COM2','COM10','COM1'});
        expect(strcmp(rrNum(1).port,'COM10') && strcmp(rrNum(2).port,'COM2') && ...
            strcmp(rrNum(3).port,'COM1'), ...
            '同分按COM数字自然大小降序：COM10>COM2>COM1（不是字典序）');
        det = gimbal.listSerialPorts();
        expect(isstruct(det) && isfield(det,'selected') && isfield(det,'details') && ...
            ischar(det.selected) && (isempty(det.ports) || ...
            strcmp(det.selected,det.details(1).port)), ...
            'listSerialPorts应合并serialportlist+Windows注册表/PnP并返回排序首选');
        if ~isempty(det.ports)
            expect(det.metadataAvailable && ~isempty(det.available), ...
                '当前Windows环境应枚举出实际COM候选与PnP描述元数据');
        end
    end

%% ======================== 组 7：目标跟踪与串口闭环 ======================
    function test_tracking()
        P = radar.defaultParams();
        cfg = track.defaultConfig();
        cfg.randomizePath = false;   % 固定回归路径用于数值基线；随机路径另在下方验证
        G = gimbal.defaultConfig();
        r = track.simulate(P,cfg);
        n = r.metrics.frames;
        expect(n==241 && numel(r.time_s)==241, '24s@10Hz默认仿真应为241帧');
        expect(size(r.rawFrame1,2)==30 && size(r.rawFrame2,2)==30, ...
            '每部雷达每帧原始上报应为官方30字节');
        expect(isequal(r.parsedTargetCount1,double(r.detected1)) && ...
            isequal(r.parsedTargetCount2,double(r.detected2)), ...
            '经编码->流式解析后的槽数应与模拟探测/丢帧真值一致');
        expect(all(r.rawFrame1(:,1:4)==repmat(ld2450.constants().header,n,1),'all') && ...
            all(r.rawFrame1(:,29:30)==repmat(ld2450.constants().footer,n,1),'all'), ...
            '每帧原始数据应以 AA FF 03 00 开头、55 CC 结尾');
        expect(r.streamParser.radar1FramesDecoded==n && ...
            r.streamParser.radar2FramesDecoded==n && ...
            r.streamParser.radar1InvalidFrames==0 && r.streamParser.radar2InvalidFrames==0, ...
            '两部雷达全部仿真帧应被增量解析器无错误解码');
        expect(r.metrics.anyDetectionRate > 0.90 && ...
            mean(r.detected1 & r.detected2) > 0.25, ...
            '默认轨迹下应保持高任意雷达检测率与有意义的重叠观测率');
        expect(r.metrics.trackAvailableRate==1, ...
            '默认轨迹（含0.4~0.6s遮挡丢帧）Kalman航迹应全程可预测，不因短遮挡丢失');
        coastIdx = strcmp(r.trackingStatus,'coasting');
        expect(any(coastIdx) && all(r.commandValid(coastIdx)) && ...
            all(isfinite(r.estimated_mm(coastIdx,1))), ...
            '遮挡期间应进入预测滑行并仍用预测位置下发云台命令');
        expect(any(r.usedMeasurements==2) && any(r.usedMeasurements==1), ...
            '跟踪器应既处理双雷达同帧融合，也处理仅单雷达观测帧');
        expect(r.metrics.rmsPositionError_mm < 100 && r.metrics.p95PositionError_mm < 150 && ...
            r.metrics.maxPositionError_mm < 350, ...
            '默认噪声/轨迹下位置误差RMS/P95/最大应在工程合理界内');
        expect(r.metrics.meanVelocityError_mm_s < 250 && ...
            r.metrics.rmsPredictionError_mm < 150, ...
            '速度估计和0.18s提前预测误差应在合理界内');
        expect(isfinite(r.metrics.meanPredictionError_mm) && r.metrics.lookahead_s==0.18, ...
            '0.18s预测误差应可统计，用于验证预测对超前控制的输入');
        expect(r.metrics.commandFrames==n && r.metrics.ackOkFrames==n && ...
            nnz(r.commandValid)==n && all(r.ackOk(r.commandValid)) && r.stopAckOk, ...
            '每帧应下发一条16字节PAN_SET且全部CRC/ACK回环成功，STOP ACK成功');
        expect(all(r.servoTravel_deg(r.commandValid)>=0 & ...
            r.servoTravel_deg(r.commandValid)<=270) && ...
            all(r.pwm_us(r.commandValid)>=G.pwmMin_us & ...
            r.pwm_us(r.commandValid)<=G.pwmMax_us), ...
            '舵机行程应始终在0..270°，PWM应在500..2500us');
        expect(r.metrics.maxSaturatedFrames==0 && r.metrics.maxRateLimitedFrames==0 && ...
            max(abs(r.actualBearing_deg(r.commandValid)-r.bearing_deg(r.commandValid)))<0.02, ...
            '默认平滑轨迹不应触发限幅/限速，虚拟舵机实际方位应跟上预测方位');
        expect(abs(r.metrics.detectionRate1-0.5892)<1e-4 && ...
            abs(r.metrics.detectionRate2-0.6224)<1e-4 && ...
            abs(r.metrics.rmsPositionError_mm-55.6870)<0.02, ...
            '默认固定种子/轨迹的检测率与位置误差应保持数值基线可复现');
        fprintf('       跟踪闭环：任意检测 %.1f%%，位置RMS %.2f mm，预测RMS %.2f mm，速度误差均值 %.1f mm/s\n', ...
            100*r.metrics.anyDetectionRate,r.metrics.rmsPositionError_mm, ...
            r.metrics.rmsPredictionError_mm,r.metrics.meanVelocityError_mm_s);
        fprintf('       舵机行程 %.2f..%.2f°，PWM %d..%d us，ACK %d/%d，STOP=%d\n', ...
            r.metrics.servoTravelMin_deg,r.metrics.servoTravelMax_deg, ...
            r.metrics.pwmMin_us,r.metrics.pwmMax_us,r.metrics.ackOkFrames, ...
            r.metrics.commandFrames,r.stopAckOk);

        % v3：每次默认运行必须随机路径；记录seed；同seed可复现。
        cfgDefault = track.defaultConfig();
        expect(cfgDefault.randomizePath && isempty(cfgDefault.pathSeed), ...
            'v3默认配置应启用每次随机路径且不固定pathSeed');
        expect(isequal(cfgDefault.pathEnvelopeX_mm,[-2800 2800]) && ...
            isequal(cfgDefault.pathEnvelopeY_mm,[600 4500]) && ...
            abs(cfgDefault.pathSpeedScale-0.70)<1e-12, ...
            'v4默认随机轨迹包络应放大到X±2800、Y600..4500mm、速度倍率0.70');
        rA = track.simulate(P,cfgDefault);
        rB = track.simulate(P,cfgDefault);
        expect(rA.randomizedPath && rB.randomizedPath && rA.pathSeed ~= rB.pathSeed && ...
            ~isequal(rA.pathConfig,rB.pathConfig) && ~isequal(rA.truth_mm,rB.truth_mm), ...
            '连续两次默认仿真应生成不同seed/不同路径/不同真值轨迹');
        eX = cfgDefault.pathEnvelopeX_mm; eY = cfgDefault.pathEnvelopeY_mm;
        expect(all(rA.truth_mm(:,1)>=eX(1)-1e-9 & rA.truth_mm(:,1)<=eX(2)+1e-9 & ...
            rA.truth_mm(:,2)>=eY(1)-1e-9 & rA.truth_mm(:,2)<=eY(2)+1e-9), ...
            '放大后的随机路径全程必须约束在可调包络内（包络在ROI内）');
        expect(diff(eX)>=5000 && diff(eY)>=3500, ...
            '默认随机轨迹范围应明显大于旧priority走廊的小轨迹');
        for rr = {rA,rB}
            rm = rr{1}.metrics;
            expect(rm.anyDetectionRate>0.90 && rm.rmsPositionError_mm<150 && ...
                rm.meanVelocityError_mm_s<300 && rm.commandFrames==241 && ...
                rm.ackOkFrames==241 && rr{1}.stopAckOk && rm.maxSaturatedFrames==0 && ...
                rm.maxRateLimitedFrames<=8, ...
                '随机路径下检测/跟踪/预测/舵机/ACK闭环仍满足默认工程阈值');
        end
        cfgS = track.defaultConfig(); cfgS.pathSeed = 20261218;
        rs1 = track.simulate(P,cfgS); rs2 = track.simulate(P,cfgS);
        expect(rs1.pathSeed==20261218 && isequal(rs1.pathConfig,rs2.pathConfig) && ...
            isequal(rs1.truth_mm,rs2.truth_mm) && ...
            abs(rs1.metrics.rmsPositionError_mm-rs2.metrics.rmsPositionError_mm)<1e-12, ...
            '给定pathSeed的随机路径必须确定性复现（日志/回归可重放）');
        fprintf('       随机路径示例：seed %.0f/%.0f，位置RMS %.2f/%.2f mm\n', ...
            rA.pathSeed,rB.pathSeed,rA.metrics.rmsPositionError_mm,rB.metrics.rmsPositionError_mm);
        % v4 可调轨迹参数：包络/速度倍率生效并仍位于ROI/自定义包络内。
        cfgC = track.defaultConfig();
        cfgC.pathEnvelopeX_mm = [-2000 2000];
        cfgC.pathEnvelopeY_mm = [1000 4200];
        cfgC.pathSpeedScale = 0.8;
        cfgC.pathSeed = 2468;
        rC = track.simulate(P,cfgC);
        expect(isequal(rC.pathConfig.envelopeX_mm,[-2000 2000]) && ...
            isequal(rC.pathConfig.envelopeY_mm,[1000 4200]) && ...
            abs(rC.pathConfig.speedScale-0.8)<1e-12 && ...
            rC.pathConfig.omegaX_rad_s >= 0.35*0.8-1e-12 && ...
            rC.pathConfig.omegaX_rad_s <= 0.65*0.8+1e-12 && ...
            rC.pathConfig.omegaY_rad_s >= 0.24*0.8-1e-12 && ...
            rC.pathConfig.omegaY_rad_s <= 0.48*0.8+1e-12, ...
            '自定义随机包络与速度倍率应写入实际pathConfig并缩放到角频率');
        expect(all(rC.truth_mm(:,1)>=-2000-1e-9 & rC.truth_mm(:,1)<=2000+1e-9 & ...
            rC.truth_mm(:,2)>=1000-1e-9 & rC.truth_mm(:,2)<=4200+1e-9), ...
            '自定义缩小/移动包络后随机轨迹仍须全程在用户包络内');
        hit=false; try, badCfg=cfgC; badCfg.pathEnvelopeX_mm=[-5000 5000]; ...
                track.randomPath(1,P,badCfg); catch, hit=true; end
        expect(hit, '超出监测ROI的随机轨迹包络应被拒绝');

        % 离群门限：从正确位置起始后，巨大跳变应被马氏门限拒绝并进入coasting
        tr = track.initTracker(); trCfg = track.defaultConfig();
        m1 = struct('global_mm',[0;3000],'radarId',1);
        [tr,info] = track.updateTracker(tr,m1,trCfg);
        expect(info.updated && info.initialized && abs(tr.x(1))<1e-9 && abs(tr.x(2)-3000)<1e-9, ...
            '首个有效观测应起始航迹，位置等于观测、速度初始为0');
        outlier = struct('global_mm',[6000;3000],'radarId',1);
        [tr,info] = track.updateTracker(tr,outlier,trCfg);
        expect(~info.updated && strcmp(info.status,'coasting') && info.missedFrames==1 && ...
            norm(info.estimated_mm-[0;3000])<20, ...
            '6000mm跳变离群应被门限拒绝，不外推该伪观测');
        expect(tr.updates==1, '离群/无观测帧不得增加有效更新计数');
        for kk = 1:trCfg.maxMissedFrames
            [tr,info] = track.updateTracker(tr,[],trCfg);
        end
        expect(~tr.initialized && strcmp(info.status,'lost') && ~info.initialized, ...
            '连续丢失超过maxMissedFrames后航迹应撤销并回到lost');
        [tr,info] = track.updateTracker(tr,m1,trCfg);
        expect(info.updated && tr.initialized && ~isempty(info.estimated_mm), ...
            '航迹撤销后下一有效观测应能重捕/重新起始');
    end

%% ======================== 组 8：GUI 交互 =================================
    function test_gui()
        app = radar_layout_simulator('Visible','off');
        cleanupApp = onCleanup(@() closeAppQuietly(app));
        drawnow;
        s0 = app.getState();
        expect(s0.validation.valid, 'GUI 应以合法的任务书初始布局启动');
        expect(abs(s0.stats.coverageRatio-0.9909) < 1e-9, ...
            'GUI 初始覆盖率应与核心函数复算一致');
        expect(strcmp(app.ui.statusTitle.Text,'安装约束通过'), '初始状态卡片应显示通过');
        expect(strcmp(app.ui.kpi.gap.valueLabel.Text,sprintf('%.2f',s0.validation.gap_mm)), ...
            'KPI 间隙卡片应显示精确间隙数值');

        % 滑块：改雷达1 X 到 -200 mm，调用实际 ValueChangedFcn 回调链
        sl = app.controls.r1x.slider; fld = app.controls.r1x.field;
        sl.Value = -200;
        cb = sl.ValueChangedFcn; cb(sl, []);
        s1 = app.getState();
        expect(abs(s1.P.radar1.x + 200) < 1e-9 && abs(fld.Value + 200) < 1e-9, ...
            '拖动 X 滑块后状态和同步数值域都应更新为 -200 mm');
        expect(abs(s1.stats.coverageRatio - 0.99047) < 1e-9 && s1.validation.valid, ...
            'R1 X 移到 -200 mm 后应重算覆盖并保持合法（数值基线）');
        expect(abs(s1.stats.coverageRatio-s0.stats.coverageRatio) > 1e-5, ...
            '移动雷达后覆盖率应实时变化，而不是缓存旧值');

        % 偏航滑块与数值域：-30° 再通过数值域设 Y=20 mm（测试字段回写滑块）
        sl = app.controls.r1yaw.slider; sl.Value = -30;
        cb = sl.ValueChangedFcn; cb(sl, []);
        s2 = app.getState();
        expect(abs(s2.P.radar1.yaw + 30) < 1e-9 && ...
            abs(app.controls.r1yaw.field.Value + 30) < 1e-9, ...
            '拖动偏航角滑块后角度与数值域应同步为 -30°');
        expect(abs(s2.stats.coverageRatio - 0.98982) < 1e-9 && s2.validation.valid, ...
            '改变 yaw 后应重算覆盖，且该测试布局仍合法');
        fld = app.controls.r1y.field; fld.Value = 20;
        cb = fld.ValueChangedFcn; cb(fld, []);
        s3 = app.getState();
        expect(abs(s3.P.radar1.y - 20) < 1e-9 && abs(app.controls.r1y.slider.Value - 20) < 1e-9, ...
            '数值域输入 Y=20 mm 应反向同步滑块并更新状态');
        expect(abs(s3.stats.coverageRatio - 0.98801) < 1e-9 && ...
            abs(s3.validation.gap_mm - 312.003561724) < 0.01, ...
            '位置/角度变化后的覆盖率与精确间隙应同步重算');

        % 目标滑块：把全局目标移动到 (0,3000) mm，核对所有显示量来自同一分析
        app.ui.target.sliderX.Value = 0; app.ui.target.sliderY.Value = 3000;
        cb = app.ui.target.sliderY.ValueChangedFcn; cb(app.ui.target.sliderY, []);
        st = app.getState();
        expect(norm(st.target - [0;3000]) < 1e-9, '目标滑块应更新全局目标为 (0,3000)');
        expect(abs(st.targetAnalysis.bearing_deg) < 1e-8, '目标在 +Y 时云台方位角应为 0°');
        expect(st.targetAnalysis.both_detected, '移动后的目标应被双雷达同时探测到');
        expect(strcmp(app.ui.targetCards(1).header.Text,'雷达 1  ·  已探测') && ...
            strcmp(app.ui.targetCards(2).header.Text,'雷达 2  ·  已探测'), ...
            '双雷达探测状态标签应实时变为已探测');
        expLocal1 = st.targetAnalysis.radar1.local_mm;
        expect(~isempty(strfind(app.ui.targetCards(1).lines(1).Text,sprintf('%+.2f',expLocal1(1)))) && ...
            ~isempty(strfind(app.ui.targetCards(1).lines(3).Text,sprintf('%.2f',st.targetAnalysis.radar1.range_mm))), ...
            '目标卡片局部 x 与距离标签应反映当前布局下的计算结果');
        expect(st.targetAnalysis.dual_difference_mm < 1e-8, ...
            '双雷达均探测时两个局部读数回算全局的差应接近 0');
        expect(~isempty(strfind(app.ui.dualSummary.Text,'双雷达共识有效')), ...
            '双雷达同时探测时应提示共识有效及残差');

        % 盲区目标与标签同步
        app.setTarget([0;0]);
        sb = app.getState();
        expect(~sb.targetAnalysis.radar1.detected && ~sb.targetAnalysis.radar2.detected, ...
            '目标置于 (0,0) 时两雷达均不应探测到（初始/当前测试布局的盲区）');
        expect(strcmp(sb.targetAnalysis.state,'双雷达盲区') && ...
            ~isempty(strfind(app.ui.dualSummary.Text,'均未探测')), ...
            '盲区状态应显示在状态结构与目标结果卡片中');
        expect(strcmp(app.ui.targetCards(1).header.Text,'雷达 1  ·  未探测') && ...
            strcmp(app.ui.targetCards(2).header.Text,'雷达 2  ·  未探测'), ...
            '盲区时两张雷达卡应显示未探测');

        % 非法安装：两雷达中心都移到 (0,0) -> 碰撞、红框、状态和 KPI 均提示
        setSlider(app,'r1x',0); setSlider(app,'r1y',0); setSlider(app,'r1yaw',-45);
        setSlider(app,'r2x',0); setSlider(app,'r2y',0); setSlider(app,'r2yaw',45);
        si = app.getState();
        expect(si.validation.collision && ~si.validation.valid, ...
            '两封装中心重合时必须判定碰撞且布局非法');
        expect(strcmp(app.ui.statusTitle.Text,'布局不可用') && ...
            strcmp(app.ui.kpi.gap.detailLabel.Text,'发生碰撞'), ...
            '非法碰撞时状态卡片和间隙 KPI 应明确提示碰撞');
        expect(isempty(strfind(app.ui.statusMessage.Text,'碰撞')) == false, ...
            '非法状态消息应包含碰撞原因');

        % 重置 + 权重可配置
        app.reset();
        sr = app.getState();
        expect(sr.validation.valid && abs(sr.P.radar1.x+150)<1e-9 && ...
            abs(sr.P.radar2.yaw-45)<1e-9 && ...
            abs(sr.stats.coverageRatio-0.9909)<1e-9, ...
            '恢复初始布局应恢复全部姿态、合法性和初始覆盖基线');
        app.setWeights([0.70 0.20 0.10]);
        sw = app.getState();
        expect(abs(sw.P.weights.coverage-0.70)<1e-12 && ...
            abs(sw.P.weights.blind-0.20)<1e-12 && ...
            abs(sw.P.weights.usefulOverlap-0.10)<1e-12, ...
            '配置的评分权重应进入状态并被后续优化读取');
        expect(~isempty(strfind(app.ui.formulaLabel.Text,'0.70')) && ...
            ~isempty(strfind(app.ui.formulaLabel.Text,'0.20')), ...
            '权重标签应实时显示当前权重');
        app.reset();

        % 预设代表点应从当前分类栅格中自动选择
        app.applyPreset('blind');
        sp = app.getState();
        expect(strcmp(sp.targetAnalysis.state,'双雷达盲区'), ...
            '“盲区”预设应选择当前分类栅格中的真实盲区点');
        app.applyPreset('overlap');
        sp = app.getState();
        expect(sp.targetAnalysis.both_detected, ...
            '“重叠区”预设应选择当前双雷达重叠点');

        % 定时巡航：目标应连续变化，暂停后停止
        t0 = app.getState().target;
        app.toggleCruise();
        pause(0.55); drawnow;
        t1 = app.getState().target;
        expect(norm(t1-t0) > 10, '开启巡航后定时器应实际移动全局目标');
        expect(~isempty(strfind(app.ui.target.cruiseButton.Text,'暂停')), ...
            '巡航时按钮文字应切换为暂停');
        app.toggleCruise();
        pause(0.25); drawnow;
        t2 = app.getState().target;
        pause(0.25); drawnow;
        t3 = app.getState().target;
        expect(norm(t3-t2) < 1e-9, '暂停巡航后目标位置不应继续漂移');
        expect(strcmp(app.ui.target.cruiseButton.Text,'开始巡航'), ...
            '暂停后按钮应恢复为开始巡航');

        % 自动优化从 GUI 回调运行：应用结果、更新滑块/状态/摘要
        app.reset();
        r = app.optimize();
        so = app.getState();
        expect(~isempty(r) && r.bestReport.valid && r.bestScore > r.initialScore + 0.03, ...
            'GUI 的自动优化应返回合法且评分提升的推荐布局');
        expect(abs(so.P.radar1.x-r.bestPose1.x)<1e-9 && ...
            abs(so.P.radar2.yaw-r.bestPose2.yaw)<1e-9 && ...
            abs(app.controls.r2yaw.slider.Value-r.bestPose2.yaw)<1e-9, ...
            '优化完成后滑块/状态应同步到推荐姿态');
        expect(so.validation.valid && abs(so.stats.coverageRatio-r.bestStats.coverageRatio)<1e-12, ...
            '优化后主图重算的覆盖与约束应与优化报告一致');
        expect(~isempty(strfind(app.ui.optSummary.Text,'已找到并应用')) && ...
            ~isempty(strfind(app.ui.optSummary.Text,'提升')), ...
            '优化结果面板应显示评分、初始基线、提升和评价依据');
        expect(~isempty(strfind(app.ui.footerStatus.Text,'自动优化完成')), ...
            '自动优化完成后页脚应反馈完成状态');

        % v4：轨迹参数页——放大包络可调、实时预览、固定seed、恢复默认。
        expect(numel(app.ui.tabs)==6 && strcmp(app.ui.tabs(5).Title,'轨迹') && ...
            strcmp(app.ui.tabs(6).Title,'说明'), ...
            'GUI应新增第5个“轨迹”页（说明页顺延第6），保持原有标签功能');
        cfgP0 = app.getPathConfig();
        expect(isequal(cfgP0.pathEnvelopeX_mm,[-2800 2800]) && ...
            isequal(cfgP0.pathEnvelopeY_mm,[600 4500]) && ...
            abs(cfgP0.pathSpeedScale-0.70)<1e-12 && isempty(cfgP0.pathSeed), ...
            '轨迹页控件初始值应来自放大后的默认随机轨迹配置');
        pc = app.ui.pathControls;
        pc.cx.field.Value = 120; pc.cx.field.ValueChangedFcn(pc.cx.field,[]);
        pc.cy.field.Value = 2450; pc.cy.field.ValueChangedFcn(pc.cy.field,[]);
        pc.halfW.field.Value = 1800; pc.halfW.field.ValueChangedFcn(pc.halfW.field,[]);
        pc.halfH.field.Value = 1300; pc.halfH.field.ValueChangedFcn(pc.halfH.field,[]);
        pc.speed.field.Value = 0.60; pc.speed.field.ValueChangedFcn(pc.speed.field,[]);
        pc.seed.field.Value = 20261218; pc.seed.field.ValueChangedFcn(pc.seed.field,[]);
        cfgP1 = app.getPathConfig();
        expect(isequal(cfgP1.pathEnvelopeX_mm,[-1680 1920]) && ...
            isequal(cfgP1.pathEnvelopeY_mm,[1150 3750]) && ...
            abs(cfgP1.pathSpeedScale-0.60)<1e-12 && cfgP1.pathSeed==20261218, ...
            '轨迹中心X/Y、X半宽、Y半高、速度倍率、seed字段应更新实际轨迹配置');
        expect(~isempty(strfind(app.ui.pathSummary.Text,'种子：固定20261218')) && ...
            ~isempty(strfind(app.ui.pathSummary.Text,'宽3600×高2600')), ...
            '轨迹参数预览应显示自定义包络宽高、幅值/频率缩放与固定seed');
        app.resetPathConfig();
        cfgP2 = app.getPathConfig();
        expect(isequal(cfgP2.pathEnvelopeX_mm,[-2800 2800]) && ...
            isequal(cfgP2.pathEnvelopeY_mm,[600 4500]) && ...
            abs(cfgP2.pathSpeedScale-0.70)<1e-12 && isempty(cfgP2.pathSeed) && ...
            isempty(strfind(app.ui.pathSummary.Text,'固定')), ...
            '“恢复默认随机轨迹”应恢复放大包络、速度0.70、自动seed并刷新预览');
        % 为GUI闭环回归固定seed，验证实际轨迹使用默认放大包络；后续回退运行也可复现。
        pc.seed.field.Value = 20261218; pc.seed.field.ValueChangedFcn(pc.seed.field,[]);
        expect(app.getPathConfig().pathSeed==20261218, 'GUI固定seed后应传给下一次仿真');

        % v3：随机路径、主图实时叠加点位、跟踪/串口标签页回放、可选串口回退
        app.ui.tabGroup.SelectedTab = app.ui.tabs(4);
        drawnow;
        tr = app.runTracking();
        ts = app.getTrackingState();
        expect(~isempty(tr) && tr.randomizedPath && isfinite(tr.pathSeed) && ...
            tr.pathSeed>0 && ts.hasResult && ts.frameCount==241, ...
            'GUI 每次运行应随机生成路径并记录pathSeed，生成241帧可回放结果');
        expect(tr.pathSeed==20261218 && ...
            isequal(tr.pathConfig.envelopeX_mm,[-2800 2800]) && ...
            isequal(tr.pathConfig.envelopeY_mm,[600 4500]) && ...
            all(tr.truth_mm(:,1)>=-2800-1e-9 & tr.truth_mm(:,1)<=2800+1e-9) && ...
            all(tr.truth_mm(:,2)>=600-1e-9 & tr.truth_mm(:,2)<=4500+1e-9), ...
            'GUI运行必须使用轨迹页设定：固定seed可复现，放大后的轨迹全程在可调包络内');
        expect(~isempty(tr) && ts.hasResult && ts.overlayCount>0 && ...
            ~isempty(strfind(app.axes.main.Title.String,'实时')), ...
            '跟踪回放应在左侧覆盖大图中叠加实时点位/轨迹overlay');
        expect(tr.metrics.anyDetectionRate>0.90 && tr.metrics.rmsPositionError_mm<110 && ...
            tr.metrics.ackOkFrames==tr.metrics.commandFrames && tr.stopAckOk, ...
            'GUI 加载当前优化布局后随机路径跟踪仍应达到检测/精度/ACK阈值');
        ssDefault = app.getSerialState();
        expect(~ssDefault.enabled && ~ssDefault.open, ...
            '默认“物理串口发送”关闭：无硬件时绝不打开或访问COM口');
        expect(app.ui.track.dtrCheck.Value && app.ui.track.rtsCheck.Value && ...
            abs(app.ui.track.bootDelay.Value-1.5)<1e-12 && ...
            isfield(ssDefault,'dtrReleased') && ~ssDefault.dtrReleased && ...
            isfield(ssDefault,'handshakeWarning') && isempty(ssDefault.handshakeWarning), ...
            'GUI跟踪页v4.2默认勾选释放DTR/RTS并等待1.5s，串口状态接口含握手字段');
        app.detectSerialPorts();
        detG = app.getSerialDetection();
        expect(~isempty(detG) && isfield(detG,'details') && ~isempty(detG.ports) && ...
            strcmp(strtrim(app.ui.track.serialPort.Value),detG.selected) && ...
            strcmp(detG.details(1).port,detG.selected) && ...
            ~isempty(strfind(app.ui.footerStatus.Text,'串口检测')) && ...
            ~isempty(strfind(app.ui.track.serialStatus.Text,'已选')), ...
            'GUI“检测端口”应调用排序检测器，选择details排序首选并显示候选/已选反馈');
        if detG.metadataAvailable
            expect(~isempty(strfind(app.ui.track.serialStatus.Tooltip,'score=')), ...
                'GUI串口检测tooltip应列出每个候选的排序分数/分类/依据供核对');
        end
        pause(0.4); drawnow;
        ts1 = app.getTrackingState();
        expect(ts1.playing && ts1.index>1 && ts1.overlayCount>0, ...
            '跟踪仿真生成后应自动回放，帧索引增加且主图点位随帧更新');
        expect(~isempty(strfind(app.ui.trackInfo.Text,'真值')) && ...
            ~isempty(strfind(app.ui.trackInfo.Text,'ACK')), ...
            '跟踪状态面板应实时显示真值/估计/预测/舵机/ACK信息');
        cmdIdx = find(tr.commandValid,1);
        decCmd = gimbal.decodePanCommand(tr.commandFrames(cmdIdx,:));
        expect(abs(decCmd.servoTravel_deg-tr.servoTravel_deg(cmdIdx))<0.006 && ...
            tr.ackOk(cmdIdx) && decCmd.ttl_ms==tr.config.gimbal.ttl_ms, ...
            'GUI 仿真产生的首条PAN_SET应能独立解码/CRC正确并带正确TTL');
        app.toggleTrackingPlayback();
        pause(0.2); drawnow;
        ts2 = app.getTrackingState();
        pause(0.25); drawnow;
        ts3 = app.getTrackingState();
        expect(~ts2.playing && ts3.index==ts2.index && ...
            strcmp(app.ui.trackBtnPause.Text,'继续回放'), ...
            '暂停回放后帧索引应停止，按钮文字应变为继续回放');
        filesTrack = app.exportTracking();
        expect(isfile(filesTrack.csv) && isfile(filesTrack.hex) && ...
            ~isempty(strfind(fileread(filesTrack.csv),'command_frame_hex')) && ...
            ~isempty(strfind(fileread(filesTrack.csv),'path_seed')) && ...
            ~isempty(strfind(fileread(filesTrack.hex),'TX 0000')), ...
            '导出跟踪日志应生成含随机种子/原始命令帧/ACK的CSV与HEX日志');
        expect(~isempty(strfind(app.ui.trackNote.Text,'闭环：')) && ...
            ~isempty(strfind(app.ui.trackNote.Text,'seed=')) && ...
            ~isempty(strfind(app.ui.footerStatus.Text,'跟踪串口日志已导出')), ...
            '仿真/导出完成后界面应反馈闭环指标与导出状态');

        % 无硬件回退：启用物理串口但填写不存在COM，不应失败阻断；自动切回虚拟。
        app.ui.track.serialEnable.Value = true;
        app.ui.track.serialPort.Value = 'COM999';
        trFB = app.runTracking();
        pause(0.25); drawnow;
        ssFB = app.getSerialState();
        expect(~isempty(trFB) && trFB.randomizedPath && ~ssFB.enabled && ...
            ~ssFB.open && ssFB.framesSent==0 && ...
            ~isempty(strfind(app.ui.track.serialStatus.Text,'失败')), ...
            '物理串口不可用/COM不存在时应自动回退仅虚拟仿真并提示失败');
        expect(app.getTrackingState().hasResult && app.getTrackingState().overlayCount>0, ...
            '串口回退后应仍完成仿真、回放并在主图显示实时点位');
        app.stopTracking();

        % 保存/载入/导出由实际 GUI 方法执行
        filesSaved = app.saveRecommended();
        expect(isfile(filesSaved.json) && isfile(filesSaved.matlab) && isfile(filesSaved.markdown), ...
            '保存推荐参数应写出 JSON、MATLAB 函数和 Markdown 三种产物');
        expect(isfile(fullfile(rootDir,'recommended_layout.json')) && ...
            isfile(fullfile(rootDir,'recommended_layout.m')), ...
            'GUI 保存的推荐参数应位于项目根目录供后续使用');
        filesExp = app.export();
        expect(isfile(filesExp.json) && isfile(filesExp.markdown), ...
            '导出结果应写出当前快照 JSON 与 Markdown');
        app.setPose(sr.P.radar1,sr.P.radar2);
        cleared = app.getTrackingState();
        expect(~cleared.hasResult && ~cleared.playing && cleared.overlayCount==0 && ...
            strcmp(app.ui.trackBtnRun.Text,'运行跟踪仿真'), ...
            '改变布局后旧跟踪结果/主图overlay应清空、计时器停止，防止串用旧姿态数据');
        app.loadSaved();
        sload = app.getState();
        expect(abs(sload.P.radar1.x-r.bestPose1.x)<1e-9 && ...
            abs(sload.P.radar2.yaw-r.bestPose2.yaw)<1e-9, ...
            '载入已保存推荐应恢复推荐姿态');
        expect(~isempty(strfind(app.ui.optSummary.Text,'已载入')), ...
            '载入推荐后面板应显示只读快照说明');
        % 退出回调修复：真实 CloseRequestFcn(src,event) 签名和 Esc 键都必须退出。
        hFig = app.figure;
        hFig.KeyPressFcn(hFig, struct('Key','escape','Modifier',{{}}));
        pause(0.1); drawnow;
        expect(~isvalid(hFig), '按 Esc 退出键应销毁图窗（修复退出键无法退出）');
        app2 = radar_layout_simulator('Visible','off');
        cleanupApp2 = onCleanup(@() closeAppQuietly(app2)); %#ok<NASGU>
        drawnow;
        h2 = app2.figure;
        h2.CloseRequestFcn(h2, []);
        pause(0.1); drawnow;
        expect(~isvalid(h2), 'CloseRequestFcn 以(src,event)双参数调用时应正常清理并销毁图窗');
    end

%% ======================== 组 6：输出产物 =================================
    function test_deliverables()
        P = radar.defaultParams();
        r = radar.optimizeLayout(P);
        % 将优化产物保存到隔离临时目录，核对机器可读输出与核心结论一致。
        tmpDir = tempname;
        mkdir(tmpDir);
        cleanTmp = onCleanup(@() removeDirQuietly(tmpDir)); %#ok<NASGU>
        files = radar.saveRecommendation(r,P,tmpDir);
        expect(isfile(files.json) && isfile(files.matlab) && isfile(files.markdown), ...
            'saveRecommendation 应生成 .json/.m/.md 三个推荐产物');
        J = jsondecode(fileread(files.json));
        expect(strcmp(J.schema,'radar-layout-result/v1') && ...
            strcmp(J.conventions.sensorOriginMode,'frontCenter') && ...
            abs(J.conventions.frontOffsetFromCenter_mm-22)<1e-12 && ...
            J.model.packageLength_mm==44 && J.model.packageWidth_mm==15, ...
            '推荐 JSON 应声明官方44×15 mm封装、统一前端中心探测原点及22 mm偏移');
        expect(abs(J.layout.radar1.center_mm(1)-r.bestPose1.x)<1e-9 && ...
            abs(J.layout.radar1.center_mm(2)-r.bestPose1.y)<1e-9 && ...
            abs(J.layout.radar1.yaw_deg-r.bestPose1.yaw)<1e-9 && ...
            abs(J.layout.radar2.center_mm(1)-r.bestPose2.x)<1e-9 && ...
            abs(J.layout.radar2.center_mm(2)-r.bestPose2.y)<1e-9 && ...
            abs(J.layout.radar2.yaw_deg-r.bestPose2.yaw)<1e-9, ...
            '推荐 JSON 中的姿态应与优化器返回的数值一致');
        expect(abs(J.layout.gap_mm-r.bestReport.gap_mm)<1e-9 && ...
            J.layout.valid && ~J.layout.collision, ...
            '推荐 JSON 应保存精确间隙及合法/无碰撞结论');
        expect(abs(J.coverage.coverageRatio-r.bestStats.coverageRatio)<1e-12 && ...
            abs(J.coverage.coveredArea_m2-r.bestStats.coveredArea_m2)<1e-9 && ...
            abs(J.coverage.overlapArea_m2-r.bestStats.overlapArea_m2)<1e-9 && ...
            abs(J.coverage.blindArea_m2-r.bestStats.blindArea_m2)<1e-9, ...
            '推荐 JSON 的覆盖/重叠/盲区面积及覆盖率应与核心结果一致');
        expect(abs(J.score-r.bestScore)<1e-9 && isfield(J,'recommendation') && ...
            J.recommendation.feasibleCoarse == r.feasibleCoarse, ...
            '推荐 JSON 应记录评分、权重依据与优化搜索元数据');
        expect(~isempty(strfind(J.target.state,'重叠覆盖')) && ...
            J.target.radar1.detected && J.target.radar2.detected && ...
            J.target.dual_difference_mm < 1e-8, ...
            '推荐快照默认目标应位于重叠区，且双雷达全局估计一致');
        MTxt = fileread(files.matlab);
        expect(~isempty(strfind(MTxt,'function layout = recommended_layout()')) && ...
            ~isempty(strfind(MTxt,'radar-layout-recommendation/v2')), ...
            '推荐 MATLAB 函数文件应为可调用函数并带版本标识');
        MDTxt = fileread(files.markdown);
        expect(~isempty(strfind(MDTxt,'安装布局与机械约束')) && ...
            ~isempty(strfind(MDTxt,'覆盖、重叠与盲区')) && ...
            ~isempty(strfind(MDTxt,'关键模型假设与使用边界')), ...
            '推荐 Markdown 报告应涵盖机械约束、覆盖统计和模型边界');

        % 根目录交付物必须能由 recommended_layout() 直接读取并与 JSON 一致
        L = recommended_layout();
        Jroot = jsondecode(fileread(fullfile(rootDir,'recommended_layout.json')));
        expect(abs(L.radar1.x-Jroot.layout.radar1.center_mm(1))<1e-9 && ...
            abs(L.radar2.yaw-Jroot.layout.radar2.yaw_deg)<1e-9 && ...
            abs(L.gap_mm-Jroot.layout.gap_mm)<1e-9 && ...
            abs(L.score-Jroot.score)<1e-9 && L.valid, ...
            '根目录 recommended_layout.m 与 recommended_layout.json 的核心数值应一致');
        expect(abs(L.coverageRatio-Jroot.coverage.coverageRatio)<1e-9 && ...
            abs(L.blindRatio-Jroot.coverage.blindRatio)<1e-9, ...
            'recommended_layout() 的覆盖/盲区比例应与根目录 JSON 一致');

        % 手动当前快照导出：独立目录，核对引用目标、布局、统计
        S = radar.exportCurrentResult(P,P.radar1,P.radar2,tmpDir);
        JC = jsondecode(fileread(S.json));
        expect(abs(JC.layout.gap_mm-radar.rectGap(P.radar1,P.radar2,P))<1e-9 && ...
            abs(JC.coverage.coveredArea_m2-radar.coverageStats(P).coveredArea_m2)<1e-9, ...
            '导出的当前快照应包含当前布局的独立可复算间隙/面积');
        expect(~isempty(strfind(fileread(S.markdown),'动态目标换算快照')), ...
            '当前快照 Markdown 应包含动态目标坐标换算章节');
        % 跟踪/串口日志导出（独立临时目录）
        trackRes = track.simulate(P);
        Tlog = track.exportLog(trackRes,tmpDir);
        expect(isfile(Tlog.csv) && isfile(Tlog.hex), ...
            'track.exportLog 应生成跟踪CSV与逐帧HEX串口日志');
        csvTxt = fileread(Tlog.csv);
        hexTxt = fileread(Tlog.hex);
        expect(~isempty(strfind(csvTxt,'command_frame_hex')) && ...
            ~isempty(strfind(csvTxt,'ack_ok')) && ...
            ~isempty(strfind(hexTxt,'TX 0000')) && ...
            ~isempty(strfind(hexTxt,'TX STOP')) && ...
            ~isempty(strfind(hexTxt,'A5 5A')), ...
            '导出日志应含完整命令/ACK hex、STOP以及控制字段');
        % 修改协议符号不应破坏圆周边界检查（界面测试不加模型分支）
        bad = P; bad.protocol.xSign = 2;
        hit = false;
        try, radar.validateParams(bad); catch, hit = true; end
        expect(hit, '协议符号只允许 ±1，非法标定应被拒绝');
    end

    function setSlider(app,key,val)
        sl = app.controls.(key).slider;
        sl.Value = val;
        cb = sl.ValueChangedFcn;
        cb(sl,[]);
    end

    function closeAppQuietly(app)
        try
            if isvalid(app.figure), app.close(); end
        catch
        end
    end

%% ======================== 通用断言与报告辅助 ============================
    function expect(condition, message)
        checkCount = checkCount + 1;
        ok = logical(condition);
        checkLog(end+1) = struct('group',currentGroup,'message',message,'passed',ok); %#ok<AGROW>
        if ~ok
            error('radar:TestFailed','%s',message);
        end
    end
end

function removeDirQuietly(path)
try
    if exist(path,'dir'), rmdir(path,'s'); end
catch
end
end

function writeUtf8(path, txt)
fid = fopen(path,'w','n','UTF-8');
assert(fid >= 0, 'radar:CannotWrite', '无法写入 %s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fwrite(fid,txt,'char');
end

function md = makeMarkdown(report)
lines = {};
lines{end+1} = '# 自动测试报告';
lines{end+1} = '';
lines{end+1} = sprintf('- 生成时间：%s',report.generatedAt);
lines{end+1} = sprintf('- 运行环境：MATLAB %s（%s）',report.matlabVersion,report.matlabRelease);
lines{end+1} = sprintf('- 结果：**%d/%d 组通过，%d 项断言，用时 %.2f s**', ...
    report.passedGroups,report.totalGroups,report.totalChecks,report.duration_s);
lines{end+1} = '- 复现命令：在项目根目录运行 `run_all_tests` 或 `addpath(''tests''); run_all_tests;`';
lines{end+1} = '';
lines{end+1} = '| 测试组 | 结果 | 断言数 | 用时/s |';
lines{end+1} = '|---|---|---:|---:|';
for k = 1:numel(report.groups)
    g = report.groups(k);
    if g.passed, tag = 'PASS'; else tag = 'FAIL'; end
    lines{end+1} = sprintf('| %s | %s | %d | %.3f |',g.name,tag,g.checks,g.duration_s); %#ok<AGROW>
end
lines{end+1} = '';
lines{end+1} = '## 断言明细';
lines{end+1} = '';
for k = 1:numel(report.checks)
    c = report.checks(k);
    if c.passed, mark = 'PASS'; else mark = 'FAIL'; end
    lines{end+1} = sprintf('- **%s** `%s` — %s',mark,strrep(c.group,'|','/'),c.message); %#ok<AGROW>
end
md = strjoin(lines,newline);
end
