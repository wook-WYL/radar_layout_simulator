function result = listSerialPorts()
%LISTSERIALPORTS 鲁棒枚举并排序COM口，选择最可能的实际物理串口（v4.1）。
%   数据源合并：
%     - serialportlist('available')：当前可用
%     - serialportlist('all')：所有已登记
%     - Windows注册表HKLM\HARDWARE\DEVICEMAP\SERIALCOMM：MATLAB枚举缺失时兜底
%     - Windows Get-PnpDevice -Class Ports：FriendlyName/InstanceId，
%       用来识别ELTIMA/VSBC/Virtual等虚拟口与CH340/CP210/FTDI等USB适配器
%   选择：gimbal.rankSerialPorts排序后的第一位；不盲目取第一个或COM1。
%   返回 result.ports/details/selected/available/registry/metadataAvailable/note。
if ispc
    regPorts = queryRegistryPorts();
    meta = queryPnpMetadata();
else
    regPorts = {}; meta = [];
end
avail = safeSerialportlist('available');
allPorts = safeSerialportlist('all');
raw = [avail(:); allPorts(:); regPorts(:)];
raw = cellfun(@(s) upper(strtrim(char(s))),raw,'UniformOutput',false);
raw = raw(~cellfun(@isempty,raw));
ports = unique(raw,'stable');
details = gimbal.rankSerialPorts(ports,meta,avail);
if isempty(details)
    result = struct('ports',{{}},'details',details,'selected','', ...
        'available',{avail},'allPorts',{allPorts},'registryPorts',{regPorts}, ...
        'metadataAvailable',~isempty(meta), ...
        'note','未检测到COM口：请检查USB转串口驱动/连接，或手动填写COM号。');
    return;
end
result = struct();
result.ports = {details.port};
result.details = details;
result.selected = details(1).port;
result.available = avail;
result.allPorts = allPorts;
result.registryPorts = regPorts;
result.metadataAvailable = ~isempty(meta);
result.note = sprintf('选用 %s；共%d个候选（serialportlist+Windows SERIALCOMM/PnP交叉检测）。', ...
    details(1).port,numel(details));
end

function out = safeSerialportlist(kind)
out = {};
try
    vals = serialportlist(kind);
    if isstring(vals) || ischar(vals), vals = cellstr(vals); end
    if iscell(vals)
        vals = vals(:);
        for k = 1:numel(vals)
            if ~isempty(vals{k}), out{end+1,1} = strtrim(char(vals{k})); end %#ok<AGROW>
        end
    end
catch
end
end

function ports = queryRegistryPorts()
% Windows注册表可能含MATLAB serialportlist暂时漏掉/占用的实际串口。
ports = {};
try
    cmd = "powershell -NoProfile -Command ""try { (Get-ItemProperty -Path 'HKLM:\HARDWARE\DEVICEMAP\SERIALCOMM').PSObject.Properties | Where-Object { $_.Value -match '^COM\d+$' } | ForEach-Object { $_.Value } } catch {}""";
    [st,out] = system(char(cmd));
    if st ~= 0 || isempty(out), return; end
    lines = regexp(out,'\r?\n','split');
    for k = 1:numel(lines)
        s = upper(strtrim(char(lines{k})));
        if ~isempty(regexp(s,'^COM\d+$','once')), ports{end+1,1} = s; end %#ok<AGROW>
    end
catch
end
end

function meta = queryPnpMetadata()
meta = repmat(struct('Port','','FriendlyName','','InstanceId','','Status',''),0,1);
try
    cmd = 'powershell -NoProfile -Command "Get-PnpDevice -PresentOnly -Class Ports | ForEach-Object { $_.Status + [char]9 + $_.FriendlyName + [char]9 + $_.InstanceId }"';
    [st,out] = system(cmd);
    if st ~= 0 || isempty(out), return; end
    lines = regexp(out,'\r?\n','split');
    for k = 1:numel(lines)
        line = strtrim(char(lines{k}));
        if isempty(line), continue; end
        parts = strsplit(line,char(9),'CollapseDelimiters',false);
        if numel(parts) < 3, continue; end
        status = strtrim(parts{1});
        instanceId = strtrim(parts{end});
        friendly = strjoin(parts(2:end-1),char(9));
        tok = regexp(friendly,'COM(\d+)','tokens','once');
        if isempty(tok)
            tok = regexp(instanceId,'COM(\d+)','tokens','once');
        end
        if isempty(tok), continue; end
        port = ['COM' tok{1}];
        meta(end+1,1) = struct('Port',port,'FriendlyName',strtrim(friendly), ...
            'InstanceId',instanceId,'Status',status); %#ok<AGROW>
    end
catch
end
end
