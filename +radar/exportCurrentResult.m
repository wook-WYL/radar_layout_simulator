function files = exportCurrentResult(P, pose1, pose2, outDir)
%EXPORTCURRENTRESULT 导出当前手动布局/目标状态的 JSON 与 Markdown 快照。
if nargin < 2 || isempty(pose1), pose1 = P.radar1; end
if nargin < 3 || isempty(pose2), pose2 = P.radar2; end
if nargin < 4 || isempty(outDir)
    outDir = fullfile(fileparts(fileparts(mfilename('fullpath'))),'output');
end
if ~exist(outDir,'dir'), mkdir(outDir); end
P.radar1 = pose1; P.radar2 = pose2;
S = radar.makeResultStruct(P,pose1,pose2);
jsonPath = fullfile(outDir,'current_result.json');
mdPath = fullfile(outDir,'current_result_report.md');
writeUtf8(jsonPath,jsonencode(S,'PrettyPrint',true));
writeUtf8(mdPath,radar.renderResultMarkdown(S,'当前布局仿真快照'));
files = struct('json',jsonPath,'markdown',mdPath,'snapshot',S);
end

function writeUtf8(path, txt)
fid = fopen(path,'w','n','UTF-8');
assert(fid >= 0, 'radar:CannotWrite', '无法写入 %s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fwrite(fid,txt,'char');
end
