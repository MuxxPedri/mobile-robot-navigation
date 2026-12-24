function c=validateConfig(c,v,mode)
% 本机配置使用明确的字段列表，不能覆盖输出路径、保护逻辑或其他控制选项。
assert(any(strcmp(mode,{'local','check','robot'})),'无效的本地模式。');
required={'enableMotion','robotName','master','localIP','poseTopic','cmdTopic','start','goal',...
    'initialHeadingDeg','bounds','excludedRect','obstacleCenters','obstacleSize','forkIndex',...
    'radius','maxV','maxW','cruise','accel'};
assert(isstruct(v) && isscalar(v) && all(isfield(v,required)),'本机配置缺少字段，请对照模板。');
assert(islogical(v.enableMotion) && isscalar(v.enableMotion),'enableMotion 需为 JSON 布尔值。');
c.enableMotion=strcmp(mode,'robot') && v.enableMotion;
if strcmp(mode,'robot')
    assert(c.enableMotion,'运动未启用，请先完成本地预演与只读检查。');
end
c.start=row(v.start,2,'start'); c.goal=row(v.goal,2,'goal');
validateattributes(v.initialHeadingDeg,{'numeric'},{'finite','real','scalar'},'config','initialHeadingDeg');
c.initialYaw=deg2rad(v.initialHeadingDeg);
c.field=row(v.bounds,4,'bounds'); c.white=c.field;
assert(all(c.field(3:4)>c.field(1:2)),'bounds 顺序应为 [xmin ymin xmax ymax]。');
c.corner=zeros(0,4);
if ~isempty(v.excludedRect)
    c.corner=row(v.excludedRect,4,'excludedRect');
    assert(all(c.corner(3:4)>c.corner(1:2)) && all(c.corner(1:2)>=c.field(1:2)) && ...
        all(c.corner(3:4)<=c.field(3:4)),'禁行矩形必须在场地内。');
end
c.paperSize=row(v.obstacleSize,2,'obstacleSize');
assert(all(c.paperSize>0),'障碍尺寸必须为正。');
c.paper=v.obstacleCenters;
if isempty(c.paper)
    assert(isnumeric(c.paper),'无障碍时使用 []。');
    c.paper=zeros(0,2);
elseif isnumeric(c.paper) && isvector(c.paper) && numel(c.paper)==2
    c.paper=reshape(c.paper,1,2);
end
validateattributes(c.paper,{'numeric'},{'2d','ncols',2,'finite','real'},'config','obstacleCenters');
validateattributes(v.forkIndex,{'numeric'},{'integer','scalar','>=',0,'<=',size(c.paper,1)},'config','forkIndex');
c.forkPaper=v.forkIndex;
if c.forkPaper>0
    offset=(c.field(1)-c.field(2))/c.grid;
    assert(abs(offset-round(offset))<1e-8,'分叉要求栅格包含 x=y 的对角线，可设置 forkIndex 为 0。');
end
for key={'radius','maxV','maxW','cruise','accel'}
    name=key{1};
    validateattributes(v.(name),{'numeric'},{'real','scalar','finite','positive'},'config',name);
    c.(name)=v.(name);
end
assert(c.cruise<=c.maxV && c.maxV<=.30 && c.maxW<=1.5,'速度上限不满足控制器限制。');
if strcmp(mode,'local'), return; end
for field={'robotName','master','localIP','poseTopic','cmdTopic'}
    name=field{1}; value=v.(name);
    assert(ischar(value) && isrow(value) && ~isempty(strtrim(value)),'请填写 %s。',name);
    c.(name)=strtrim(value);
end
assert(~isempty(regexp(c.robotName,'^[A-Za-z0-9_-]+$','once')),'robotName 只允许字母、数字、下划线和短横线。');
port=regexp(c.master,'^http://[a-zA-Z0-9.-]+:([0-9]{1,5})/?$','tokens','once');
assert(~isempty(port) && str2double(port{1})>=1 && str2double(port{1})<=65535,'master 必须为 http://主机:端口。');
assert(~isempty(regexp(c.localIP,'^[0-9]{1,3}(\.[0-9]{1,3}){3}$','once')) && ...
    all(str2double(strsplit(c.localIP,'.'))<=255) && ~startsWith(c.localIP,'0.'),'请填写本机网卡 IPv4 地址。');
for topic={c.poseTopic,c.cmdTopic}
    assert(~isempty(regexp(topic{1},'^/[a-zA-Z0-9_]+(/[a-zA-Z0-9_]+)*$','once')),'请填写完整的 ROS 绝对话题。');
end
assert(~strcmp(c.poseTopic,c.cmdTopic),'位姿和速度话题不能相同。');
end

function x=row(x,n,name)
validateattributes(x,{'numeric'},{'vector','numel',n,'real','finite'},'config',name);
x=reshape(x,1,n);
end
