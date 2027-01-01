function ranked = rankSerialPorts(ports, metadata, availablePorts)
%RANKSERIALPORTS 按“更像实际物理串口”对COM口排序（v4.1串口检测改进）。
%   ranked = gimbal.rankSerialPorts(ports, metadata, availablePorts)
%   ports: cellstr/string，如 {'COM1','COM2','COM11'}；
%   metadata: 可选数组，字段 Port/FriendlyName/InstanceId/Status（来自PnP）；
%   availablePorts: 可选，当前serialportlist('available')返回的端口。
%   规则（从高到低）：
%     1) 识别为USB转串口/CH340/CP210/FTDI/CDC等物理适配器：最高；
%     2) PnP未提供名称的可用端口（例如仅出现在SERIALCOMM/serialportlist的
%        实际设备）：次高，不因系统缺元数据而被忽略；
%     3) 有名称但非虚拟命名的系统端口：中等；
%     4) 识别为ELTIMA/VSBC/VSPD/Virtual/VMware/Bluetooth等虚拟类：降权。
%   同分先取available，再取COM编号更大者（自然数值比较，COM11>COM2>COM1）；
%   最后按COM编号降序。此排序是启发式，检测结果窗口会列出所有候选供人工核对。
if nargin < 1 || isempty(ports)
    ranked = emptyDetails();
    return;
end
if nargin < 2, metadata = []; end
if nargin < 3 || isempty(availablePorts), availablePorts = ports; end
if ischar(ports) || isstring(ports), ports = cellstr(ports); end
if ischar(availablePorts) || isstring(availablePorts), availablePorts = cellstr(availablePorts); end
availUpper = upper(string(strtrim(availablePorts(:))));
met = normalizeMetadata(metadata);
ranked = emptyDetails();
seen = strings(0,1);
for k = 1:numel(ports)
    p = upper(strtrim(char(ports{k})));
    if isempty(regexp(p,'^COM\d+$','once')) || any(seen==string(p)), continue; end
    seen(end+1,1) = string(p); %#ok<AGROW>
    comNum = str2double(regexp(p,'\d+','match','once'));
    friendly = ''; instanceId = ''; pnpStatus = '';
    for m = 1:numel(met)
        if strcmpi(char(met(m).Port),p)
            friendly = char(met(m).FriendlyName);
            instanceId = char(met(m).InstanceId);
            pnpStatus = char(met(m).Status);
            break;
        end
    end
    text = lower([friendly ' ' instanceId]);
    isVirtual = ~isempty(regexpi(text,'(eltima|vsbc|vspd|virtual|vmware|virtualbox|bluetooth|com0com|虚拟串口|蓝牙)','once'));
    isUsbSerial = ~isempty(regexpi(text,'(usb|ch340|ch341|cp210|pl2303|ft232|ftdi|silicon labs|prolific|arduino|stm32|cdc|acm)','once'));
    isAvail = any(availUpper == string(p));
    if isVirtual
        base = 10; cls = 'virtual'; reason = '虚拟/蓝牙/回环类串口，降权';
    elseif isUsbSerial
        base = 100; cls = 'usb'; reason = 'USB转串口/物理硬件设备';
    elseif ~isempty(friendly)
        base = 60; cls = 'system'; reason = '系统命名端口（未识别为虚拟）';
    else
        base = 75; cls = 'unknown'; reason = 'PnP未提供名称，优先于已知虚拟口';
    end
    score = base + 20*double(isAvail) + min(comNum,9999)/100000;
    if ~isAvail
        reason = [reason '；当前不在available列表'];
    end
    if isempty(friendly), friendlyDisplay = '(未提供PnP名称)'; else, friendlyDisplay = friendly; end
    entry = struct('port',p,'comNumber',comNum,'score',score, ...
        'available',isAvail,'friendlyName',friendlyDisplay,'instanceId',instanceId, ...
        'pnpStatus',pnpStatus,'classification',cls,'reason',reason);
    if isempty(ranked), ranked = entry; else, ranked(end+1,1) = entry; end %#ok<AGROW>
end
if numel(ranked) > 1
    keys = [[ranked.score].', [ranked.comNumber].'];
    [~,idx] = sortrows(keys,[-1 -2]);
    ranked = ranked(idx);
end
end

function met = normalizeMetadata(metadata)
met = repmat(struct('Port','','FriendlyName','','InstanceId','','Status',''),0,1);
if isempty(metadata), return; end
if ~isstruct(metadata), return; end
fields = fieldnames(metadata);
for k = 1:numel(metadata)
    e = struct('Port','','FriendlyName','','InstanceId','','Status','');
    if ismember('Port',fields) && ~isempty(metadata(k).Port), e.Port = char(metadata(k).Port); end
    if ismember('FriendlyName',fields) && ~isempty(metadata(k).FriendlyName), e.FriendlyName = char(metadata(k).FriendlyName); end
    if ismember('InstanceId',fields) && ~isempty(metadata(k).InstanceId), e.InstanceId = char(metadata(k).InstanceId); end
    if ismember('Status',fields) && ~isempty(metadata(k).Status), e.Status = char(metadata(k).Status); end
    if ~isempty(e.Port), met(end+1,1) = e; end %#ok<AGROW>
end
end

function d = emptyDetails()
d = repmat(struct('port','','comNumber',0,'score',0,'available',false, ...
    'friendlyName','','instanceId','','pnpStatus','','classification','', ...
    'reason',''),0,1);
end
