function files = saveRecommendation(result, P, outDir)
%SAVERECOMMENDATION 保存推荐布局为 JSON、MATLAB 函数文件和 Markdown 报告。
%   files = radar.saveRecommendation(result,P,outDir)
%   result 是 radar.optimizeLayout 的返回值（或含 bestPose1/bestPose2 的 struct）。
if nargin < 2 || isempty(P), P = radar.defaultParams(); end
if nargin < 3 || isempty(outDir)
    outDir = fileparts(fileparts(mfilename('fullpath')));
end
if isfield(result,'bestPose1'), p1 = result.bestPose1; p2 = result.bestPose2;
elseif isfield(result,'radar1') && isfield(result,'radar2'), p1 = result.radar1; p2 = result.radar2;
else, error('radar:InvalidResult','result 需含 bestPose1/2 或 radar1/2。'); end
Pbest = P;
Pbest.radar1 = p1; Pbest.radar2 = p2;
S = radar.makeResultStruct(Pbest,p1,p2);
if isfield(result,'bestScore')
    S.recommendation = struct('source','radar.optimizeLayout', ...
        'bestScore',result.bestScore,'initialScore',result.initialScore, ...
        'scoreImprovement',result.scoreImprovement, ...
        'method',result.method,'coarseCandidates',result.coarseCandidates, ...
        'feasibleCoarse',result.feasibleCoarse,'evaluations',result.evaluations, ...
        'seedCount',result.seedCount,'elapsed_s',result.elapsed_s, ...
        'coarseGridStep_mm',result.gridStepCoarse_mm, ...
        'refineGridStep_mm',result.gridStepRefine_mm, ...
        'finalGridStep_mm',result.gridStepFine_mm);
    initialS = struct('status',result.initialReport, 'score',result.initialScore, ...
        'coverage',result.initialStats);
    S.recommendation.initialSnapshot = initialS;
end
if ~exist(outDir,'dir'), mkdir(outDir); end
jsonPath = fullfile(outDir,'recommended_layout.json');
mPath = fullfile(outDir,'recommended_layout.m');
mdPath = fullfile(outDir,'recommended_layout_report.md');
writeUtf8(jsonPath,jsonencode(S,'PrettyPrint',true));
writeUtf8(mdPath,radar.renderResultMarkdown(S,'推荐安装布局与评价依据'));
writeUtf8(mPath,renderMFile(S,p1,p2));
files = struct('json',jsonPath,'matlab',mPath,'markdown',mdPath,'snapshot',S);
end

function txt = renderMFile(S,p1,p2)
if S.layout.valid, validText = 'true'; else, validText = 'false'; end
T = {
'function layout = recommended_layout()'
'%RECOMMENDED_LAYOUT 自动生成的推荐布局（仅用于机械方案论证/后续云台标定）。'
'% 长度 mm，角度 deg；x/y 为封装几何中心，探测原点=封装前端面中心。'
'% 修改参数后应重新运行 radar.optimizeLayout 并重算，不要手工只改一个派生量。'
''
'layout = struct();'
sprintf('layout.modelVersion = ''radar-layout-recommendation/v2'';')
sprintf('layout.radar1 = struct(''x'', %.12g, ''y'', %.12g, ''yaw'', %.12g);',p1.x,p1.y,p1.yaw)
sprintf('layout.radar2 = struct(''x'', %.12g, ''y'', %.12g, ''yaw'', %.12g);',p2.x,p2.y,p2.yaw)
sprintf('layout.gap_mm = %.12g;',S.layout.gap_mm)
sprintf('layout.sensor_origin1_mm = [%.12g %.12g];',S.layout.radar1.sensor_origin_mm(1),S.layout.radar1.sensor_origin_mm(2))
sprintf('layout.sensor_origin2_mm = [%.12g %.12g];',S.layout.radar2.sensor_origin_mm(1),S.layout.radar2.sensor_origin_mm(2))
sprintf('layout.coverageRatio = %.12g;',S.coverage.coverageRatio)
sprintf('layout.blindRatio = %.12g;',S.coverage.blindRatio)
sprintf('layout.overlapOverCoverage = %.12g;',S.coverage.overlapOverCoverage)
sprintf('layout.coveredArea_m2 = %.12g;',S.coverage.coveredArea_m2)
sprintf('layout.overlapArea_m2 = %.12g;',S.coverage.overlapArea_m2)
sprintf('layout.blindArea_m2 = %.12g;',S.coverage.blindArea_m2)
sprintf('layout.score = %.12g;',S.score)
sprintf('layout.valid = %s;',validText)
'layout.conventions = struct(''global'',''X right, Y forward'',''yawZero'',''+Y'',''yawPositive'',''toward +X/right'',''localOrigin'',''front-face center'');'
'layout.note = ''v2: 按用户确认的官方裸模块44x15mm建模，较早的400x15/40mm假设已废弃。'';'
'end'
};
txt = strjoin(T,newline);
end

function writeUtf8(path, txt)
fid = fopen(path,'w','n','UTF-8');
assert(fid >= 0, 'radar:CannotWrite', '无法写入 %s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fwrite(fid,txt,'char');
end
