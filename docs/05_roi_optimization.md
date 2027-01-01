# v3：ROI 区域大小设定优化与解释

实现：[+radar/optimizeROI.m](../+radar/optimizeROI.m)、[+radar/optimizeLayoutAndROI.m](../+radar/optimizeLayoutAndROI.m)、`P.roiSearch`；机器结果 [output/roi_optimization.json](../output/roi_optimization.json)。默认参数见 [+radar/defaultParams.m](../+radar/defaultParams.m)。

## 1. 为什么不能直接最大化“覆盖率”

覆盖率=并集覆盖面积/ROI面积，盲区率=盲区面积/ROI面积。若不限制ROI，把ROI缩到任意小的全覆块，覆盖率可接近100%，但把真正要监测的目标区域裁掉了——这是指标游戏。因此 v3 不把 ROI 单纯当作统计边界，而把它视为**监测合同 + 工程约束**：

1. ROI 必须是**完整包含优先目标走廊**的矩形。默认优先走廊 `P.priorityX_mm=[-1500,1500]`、`P.priorityY_mm=[1000,5000]`（12 m²），代表跟踪任务真正关心的目标运动范围；ROI不能切掉它。
2. ROI 四角相对云台的方位必须落在270°水平舵机可达范围（默认±135°）内，避免统计一大片云台看得到的雷达盲区或看得到但转不到的区域。
3. 并集覆盖率必须达到**质量门槛** `P.roiSearch.minCoverageRatio`（默认 **0.985 = 98.5%**）：不能为了扩大绝对面积把大块无法覆盖的远端区域塞进ROI。
4. 在这些硬约束下，**最大化实际被至少一部雷达覆盖的绝对面积 coveredArea（m²）**，不是最大化比例；并列时选覆盖率更高，再选ROI更小。这样“扩大ROI”会因增加真实覆盖而受益，但无法靠无限塞入盲区拉面积。

这是确定性工程启发式，不声称全局数学最优；它明确依赖优先走廊、质量门槛、布局、雷达距离/角度和舵机范围等假设。实际项目应据现场目标运动范围修改 priority/roiSearch 再优化。

## 2. 搜索空间与算法

默认 `P.roiSearch`：

| 字段 | 默认 | 说明 |
|---|---:|---|
| `widthMin_mm`,`widthMax_mm`,`widthStep_mm` | 3000,9000,200 | 对称宽度候选（相对 priorityX 中心） |
| `depthMin_mm`,`depthMax_mm`,`depthStep_mm` | 5000,7200,100 | 深度候选：ROI Y=[yMin,yMin+D] |
| `yMin_mm` | 0 | ROI 前边界（安装区/目标入口） |
| `minCoverageRatio` | 0.985 | 必须达到的并集覆盖率 |

算法（[optimizeROI.m](../+radar/optimizeROI.m)）：

1. 在 `Wmax×Dmax` 范围内按 `P.gridStep_mm=20mm` 建栅格，调用统一 `radar.coveragePoints`（沿前端面原点、min/max距离、FOV）得 `cov1,cov2`；对并集/重叠掩码做二维前缀积分图；
2. 对每个 `(W,D)` 计算候选ROI边界的整数栅格索引，检查：
   - 完整包含 `priorityX/Y`；
   - 四角为 `(xSym±W/2, yMin或yMin+D)`，用 `atan2d` 求方位并检查在 `gimbal.defaultConfig().bearingRange_deg` 内；
   - `coveredArea/ROI面积 >= minCoverageRatio`；
3. 在可行候选里取 `coveredArea` 最大者；用 `radar.coverageStats` 对所选ROI独立复算，校验与搜索结果一致；
4. 输出全部候选数量、可行数量、所选宽/深、面积、覆盖/重叠/盲区/有效重叠与评分。默认搜索713个候选、208个可行，耗时约0.1s。

默认 `roiX_mm=[-4000,4000]`、`roiY_mm=[0,5000]` 即 **8000×5000mm=40m²**。它不是拍脑袋：是对当前v3推荐布局在713候选中选出的稳定解。

## 3. 与布局的联合优化（避免循环依赖）

ROI 大小影响布局评分（覆盖率/盲区率分母），布局又影响ROI能覆盖多少。v3用交替优化到不动点：

```text
给定P
  repeat:
    layout = radar.optimizeLayout(P)      % 在当前ROI下优化布局
    roi    = radar.optimizeROI(P,layout poses) % 在固定布局下优化ROI
    P.roiX/Y = roi.roiX/Y
  until ROI不变或达到maxIterations
```

`radar.optimizeLayoutAndROI`实现此流程；初始P已是v3稳定解，正常1次迭代即收敛（布局评分/ROI结果也一致）。

v3推荐的稳定性/数值：

- ROI `[-4000,4000]×[0,5000]` → R1=(-212.5, 6.25, +31.25°)、R2=(212.5, 6.25, -31.25°)；精确间隙389.3503mm、板边余量119.675mm；在此布局上再调用 `optimizeROI` 回到同一ROI/同一覆盖率/同一评分 `0.7283713333`（测试组4验证）。
- 在v3 ROI下：覆盖39.4328m²、重叠15.496m²、盲区0.5672m²、覆盖率98.582%、盲区率1.418%、重叠/总覆盖39.2972%、有效重叠率91.1333%、评分0.7283713。 
- 初始(固定)布局在新ROI下：覆盖率99.09%、盲区率0.91%、覆盖39.636m²、重叠5.1088m²、盲区0.364m²、评分0.6840833；自动优化评分提升0.044288。

## 4. 相比旧默认ROI的实测收益（同一推荐v3布局）

| 指标 | 旧v2默认 ROI `[-3000,3000]×[0,6000]` 36m² | v3优化 ROI `[-4000,4000]×[0,5000]` 40m² |
|---|---:|---:|
| 覆盖面积 | 34.8408 m² | **39.4328 m²**（+4.5920） |
| 盲区面积 | 1.1592 m² | **0.5672 m²**（−0.5920） |
| 覆盖率 | 96.78% | **98.582%** |
| 盲区率 | 3.22% | **1.418%** |
| ROI面积 | 36 m² | 40 m² |
| 重叠面积（总） | 19.72 m² | 15.496 m² |
| 有效重叠率（优先走廊） | 91.1333% | **91.1333%**（优先区不变） |

解释：

- 旧ROI在Y方向到6000mm，而两内聚雷达在Y>5000远端/边角的覆盖形状不匹配，包含一块盲角；v3把Y上界改为5000mm，把这部分低质量远端裁掉，同时把X半宽从3000mm扩展到4000mm。结果是**更宽、更浅、总面积更大**的ROI，绝对覆盖增加4.59m²、盲区减少0.59m²、覆盖率与盲区率都改善。这不是靠缩小总面积刷比例（面积从36增到40m²），也不是让ROI脱离任务：优先走廊完整保留、四角在±135°舵机可达范围、覆盖率≥98.5%。
- 代价/边界：新ROI的监测纵深承诺由6000mm降到5000mm。旧ROI在Y=5000–6000有更多重叠（总重叠19.72→15.50m²），如果应用必须监控到6000mm，应保留/提高 `roiSearch.depthMin_mm=6000` 或直接设`roiY_mm=[0,6000]`后重新优化布局；不能假定v3 ROI对任何任务都适用。
- 新ROI仍比旧ROI大且覆盖更高；因此若没有“必须到6m”的硬需求，v3 ROI是更合理的默认。此结论是在当前44×15mm、雷达距离6000mm、前向扇形120°、权重0.65/0.25/0.10、优先走廊等假设下；改变任一假设应重新跑联合优化并审阅 [roi_optimization.json](../output/roi_optimization.json)。

## 5. 质量门槛敏感性（固定v3推荐布局）

修改 `P.roiSearch.minCoverageRatio` 后可看到取舍（宽度/深度/绝对覆盖会变化）：

| 最低覆盖率 q | 选中 W×D（mm） | ROI面积 m² | 实际覆盖率 | 覆盖 m² | 盲区 m² | 可行候选 | 优先有效重叠 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.980 | 8200×5000 | 41.0 | 98.2556% | 40.2848 | 0.7152 | 228 | 91.1333% |
| **0.985（默认）** | **8000×5000** | **40.0** | **98.5820%** | **39.4328** | **0.5672** | **208** | **91.1333%** |
| 0.990 | 7600×5000 | 38.0 | 99.1326% | 37.6704 | 0.3296 | 188 | 91.1333% |
| 0.995 | 7200×5000 | 36.0 | 99.5489% | 35.8376 | 0.1624 | 158 | 91.1333% |

门槛越高，ROI收窄、盲区更少但绝对覆盖下降；q=0.985 在覆盖面积与质量之间折中并给出40m²/8000×5000稳定解。q不是越高越好，必须按任务对盲区/覆盖范围的真实要求决定。

## 6. 怎样复现/修改

```matlab
P = radar.defaultParams();
% 推荐布局下的ROI搜索/稳定解验证：
L = recommended_layout();
r = radar.optimizeROI(P,struct('x',L.radar1.x,'y',L.radar1.y,'yaw',L.radar1.yaw), ...
                          struct('x',L.radar2.x,'y',L.radar2.y,'yaw',L.radar2.yaw));
assert(isequal(r.roiX_mm,P.roiX_mm) && isequal(r.roiY_mm,P.roiY_mm));

% 从另一组初始ROI/优先走廊重新联合优化（可能多次迭代/数秒）：
P2 = P; P2.roiX_mm=[-3000 3000]; P2.roiY_mm=[0 6000];
j = radar.optimizeLayoutAndROI(P2);

% 只改质量门槛（在给定布局下）：
Pq = P; Pq.roiSearch.minCoverageRatio = 0.99;
rq = radar.optimizeROI(Pq,Pq.radar1,Pq.radar2);
```

修改ROI搜索范围需保证所有边界与 `gridStep_mm` 对齐（`validateParams`检查），优先走廊必须落在可搜索范围内。布局/距离/FOV/权重改变后，当前ROI不一定是新稳定解；应重新调用 `optimizeLayoutAndROI`并重建推荐/截图/文档。ROI改变也会改变主图矩形、覆盖统计分母和自动布局评分，属预期行为。
