function P = defaultParams()
%DEFAULTPARAMS 双 LD2450 布局仿真的唯一集中参数源（长度 mm，角度 deg）。
%
% 修改仿真假设时优先修改本文件；GUI、优化、测试和导出均读取同一组字段。
% 注意：本模型采用“封装前端面中心”作为探测原点。P.radar1/2 的 x,y
% 是封装几何中心（机械安装位置），其探测原点由长边半长沿 yaw 前向偏移得到。

P = struct();
P.modelVersion = '1.0';
P.lengthUnit = 'mm';
P.angleUnit = 'deg';

% ---- 机械包络与安全约束 -------------------------------------------------
% 按用户确认/官方产品资料：HLK-LD2450 裸模块外形约 15 mm x 44 mm。
% 长边 44 mm 沿雷达正前方（局部 +y），宽边 15 mm 沿左右方向（局部 x）。
P.packageLength_mm = 44;       % 沿雷达正前方（局部 +y），官方模组长度
P.packageWidth_mm = 15;        % 沿雷达左右方向（局部 x），官方模组宽度
P.minGap_mm = 5;               % 两个矩形封装间要求的最小欧氏间隙
P.boardX_mm = [-350 350];      % 安装底板边界，全局 X
P.boardY_mm = [-300 300];      % 安装底板边界，全局 Y
P.yawRange_deg = [-180 180];   % 允许的安装偏航角范围
P.gimbal_mm = [0; 0];          % 云台旋转中心的全局坐标

% ---- 探测模型（全部是二维俯视仿真初始假设，不是厂家逐台保证值） -------
P.fov_deg = 120;               % 水平视场角，局部 x 轴两侧各 60 deg
P.verticalFov_deg = 70;        % 仅记录，二维俯视模型不使用俯仰覆盖
P.maxRange_mm = 6000;          % 仿真最大探测距离
P.minRange_mm = 200;           % 仿真最小探测距离（从探测原点量起）
P.sensorOriginMode = 'frontCenter'; % 唯一允许值；见 poseToGeometry

% ---- 监测区 ROI、绘制视野和统计栅格 -------------------------------------
% v3: ROI 不再只用任务初值 [-3000,3000]x[0,6000]；见 P.roiSearch 与
% radar.optimizeROI：在必须包含优先目标走廊、覆盖质量>=minCoverageRatio、
% 且所有角点位于270°水平舵机可达方位内等约束下，最大化实际覆盖面积，
% 避免通过把ROI缩得很小来“刷高”覆盖率。当前默认值为对推荐布局的稳定解。
P.roiX_mm = [-4000 4000];      % 盲区/覆盖率只在这个工程 ROI 内统计（优化后40m²）
P.roiY_mm = [0 5000];
P.viewX_mm = [-5400 5400];     % 仅决定坐标轴显示，不参与面积分母
P.viewY_mm = [-1200 6900];
P.gridStep_mm = 20;            % ROI 与优先区宽度须能被它整除
% 优先关注区域（目标运动走廊），用于让“有效重叠”有明确工程含义：
% usefulOverlapRatio = 优先区内双雷达重叠面积 / 优先区面积。
P.priorityX_mm = [-1500 1500];
P.priorityY_mm = [1000 5000];
% ROI尺寸搜索：宽度以 xCenter=mean(priorityX) 对称，深度 yMin..D；
% 目标 = 满足 coverageRatio>=minCoverageRatio 且包含优先走廊时，最大化
% 被至少一部雷达覆盖的绝对面积 coveredArea（不是最大化覆盖率比例）。
P.roiSearch = struct( ...
    'widthMin_mm',3000,'widthMax_mm',9000,'widthStep_mm',200, ...
    'depthMin_mm',5000,'depthMax_mm',7200,'depthStep_mm',100, ...
    'yMin_mm',0,'minCoverageRatio',0.985);

% ---- 初始布局（任务书初值，仅作仿真起点，不是最终机械参数） -------------
P.radar1 = struct('x', -150, 'y', 0, 'yaw', -45);
P.radar2 = struct('x',  150, 'y', 0, 'yaw',  45);

% ---- 动态目标与评分权重 ------------------------------------------------
P.target_mm = [0; 3000];       % 动态目标的全局坐标
% 默认更重视整体覆盖与盲区，仅给优先走廊内的有效重叠较小权重；
% 不直接奖励整个 ROI 的重叠面积，避免“重叠越大越好”的误导。
P.weights = struct('coverage', 0.65, 'blind', 0.25, 'usefulOverlap', 0.10);

% ---- 自动布局搜索参数 ---------------------------------------------------
P.search.coarseGridStep_mm = 100;  % 对称粗搜的覆盖栅格
P.search.refineGridStep_mm = 50;   % 局部精修的覆盖栅格
P.search.positionStep_mm = 25;     % 对称粗搜位置步长
P.search.yawStep_deg = 5;          % 对称粗搜偏航步长
P.search.localStepXY_mm = 25;      % 六自由度精修初始步长
P.search.localStepYaw_deg = 5;
P.search.minStepXY_mm = 3.125;     % 每轮无改进时减半，到此停止
P.search.minStepYaw_deg = 0.625;
P.search.maxSeeds = 6;             % 进入六自由度精修的对称候选数
P.search.maxIterations = 80;       % 单个种子的最大模式搜索迭代数
% 自动优化时的装配余量偏好：建议候选的封装到每个底板边至少留这么多。
% 注意 validateLayout 的硬合法性仍以“不超出边界”为准；此余量只作用于优化筛选。
P.search.minBoardMargin_mm = 5;

% ---- LD2450 协议/标定适配 -----------------------------------------------
% 原始 X 正值=面向正前方时右侧、Y 正值=前方；若实测镜像，将 xSign 改为 -1。
% 本工具不解析串口原始帧，原始帧须先按 LD2450 的符号位风格规则解码为 mm。
P.protocol.xSign = 1;
P.protocol.ySign = 1;

radar.validateParams(P);
end
