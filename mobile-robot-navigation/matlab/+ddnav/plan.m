function p = plan(c,start,goal,optimized)
% 使用 Theta*。栅格多加半个对角线，之后再用连续碰撞检测复核。
assert(c.l>0 && c.k>0 && c.period>0 && c.dt>0 && c.lambda>=0 && ...
    c.stopPad>0 && c.planPad>=c.smoothPad && c.smoothPad>c.stopPad && ...
    c.cruise>0 && c.cruise<=c.maxV && c.maxV<=.30 && c.maxW>0 && c.maxW<=1.5 && c.accel>0,...
    '参数或安全余量不合理，请检查 config/robot.local.json。');
assert(size(c.paper,2)==2 && all(isfinite(c.paper),'all'),'障碍物中心应为 N×2 矩阵。');
for i=1:size(c.paper,1)
    a=c.paper(i,:)-c.paperSize/2; b=c.paper(i,:)+c.paperSize/2;
    assert(all(a>c.white(1:2)) && all(b<c.white(3:4)) && ...
        (isempty(c.corner) || any(a>c.corner(3:4)) || any(b<c.corner(1:2))) && ...
        ~any(all(abs(c.paper(1:i-1,:)-c.paper(i,:))<c.paperSize,2)),'第 %d 个障碍物超出通行区或与其他障碍物重叠。',i);
end
assert(ddnav.free(start,c,c.planPad),'起点不满足净空要求。请核对动捕坐标、障碍物和通行区。');
assert(ddnav.free(goal,c,c.planPad),'终点不满足净空要求，请更换终点。');
assert(norm(start-goal)>.10,'起终点过近，无需发车。');
if isfield(c,'direct') && c.direct
    assert(ddnav.free([start;goal],c,c.planPad),'直线段净空不足，请改用规划入口。');
    p=struct('xy',[start;goal],'raw',[start;goal],'goal',goal,'optimized',false,...
        'selected',0,'duration',NaN,'lambda',0);
    return
end
origin=c.field(1:2); step=c.grid;
[X,Y]=ndgrid(origin(1):step:c.field(3),origin(2):step:c.field(4));
r=c.radius+c.planPad+step/sqrt(2);
% 车身为圆，障碍物和内凹禁区按点到实心矩形的欧氏距离膨胀，外沿仍保留半格对角线。
blocked = X<=c.white(1)+r | X>=c.white(3)-r | Y<=c.white(2)+r | Y>=c.white(4)-r;
boxes=[c.corner;c.paper-c.paperSize/2 c.paper+c.paperSize/2];
for i=1:size(boxes,1)
    dx=max(0,max(boxes(i,1)-X,X-boxes(i,3)));
    dy=max(0,max(boxes(i,2)-Y,Y-boxes(i,4)));
    blocked=blocked | hypot(dx,dy)<=r;
end
s=connectNode(start,X,Y,blocked,c); g=connectNode(goal,X,Y,blocked,c);
% 沿 L 形通行区的对角线 x=y 寻找分叉障碍物两侧连续可通行区间的中点。
% 两端在同一侧时走普通 Theta*，无需特意绕回分叉。
S=sign(start(1)-start(2)); G=sign(goal(1)-goal(2));
if c.forkPaper==0 || S*G>=0 || min(abs([start(1)-start(2),goal(1)-goal(2)]))<2*step
    q=oneLeg(c,start,goal,s,g,blocked);
    assert(~isempty(q),'找不到连接起终点的安全路线。');
    p=makeTrajectory(c,q,goal,optimized); p.selected=0; return
end
cut=X-Y;
diagCells=find(~blocked & abs(cut)<1e-8);
center=mean(c.paper(c.forkPaper,:));
midpoints=nan(2,2); legs=inf(2,2); candidates=cell(1,2);
for side=1:2
    % A 位于障碍物的左上方，B 位于纸的右下方。不可行的一侧不参与选择。
    direction=3-2*side;
    idx=diagCells(direction*(X(diagCells)-center)>0);
    if isempty(idx), continue; end
    [~,order]=sort(abs(X(idx)-center)); idx=idx(order);
    last=find(abs(diff(X(idx)))>1.1*step,1);
    if ~isempty(last), idx=idx(1:last); end
    m=mean([X(idx) Y(idx)],1);
    if ~ddnav.free(m,c,c.planPad), continue; end
    [~,k]=min(abs(X(idx)-m(1)));
    [i,j]=ind2sub(size(X),idx(k)); node=[i j];
    % 分别限制两段搜索的半平面，防止绕过另一通道后再折回中点。
    left=oneLeg(c,start,m,s,node,blocked | (S*cut < -1e-8));
    right=oneLeg(c,m,goal,node,g,blocked | (G*cut < -1e-8));
    if isempty(left) || isempty(right), continue; end
    midpoints(side,:)=m;
    legs(side,:)=[sum(vecnorm(diff(left),2,2)) sum(vecnorm(diff(right),2,2))];
    candidates{side}=makeTrajectory(c,[left;right(2:end,:)],goal,optimized);
end
distances=sum(legs,2);
[best,choice]=min(distances);
assert(isfinite(best),'两个绕行方向都不可通行，请核对障碍物坐标与起终点。');
p=candidates{choice}; p.selected=choice; p.options=candidates;
p.midpoints=midpoints; p.legs=legs; p.distances=distances;
end

function route=oneLeg(c,start,goal,s,g,blocked)
% Theta* 搜索与可见性剪枝只在当前路段内进行，不跨过通道中点。
route=[];
if blocked(s(1),s(2)) || blocked(g(1),g(2)), return; end
[ix,iy]=find(blocked);
nodes=theta_search([s;ix iy;g],size(blocked,1),size(blocked,2));
if isempty(nodes), return; end
raw=[start;c.field(1:2)+c.grid*(nodes-1);goal];
raw=raw([true;vecnorm(diff(raw),2,2)>1e-8],:);
route=raw(1,:); i=1;
while i<size(raw,1)
    j=size(raw,1);
    while j>i+1 && ~ddnav.free(raw([i j],:),c,c.planPad), j=j-1; end
    route(end+1,:)=raw(j,:); i=j; %#ok<AGROW>
end
if ~ddnav.free(route,c,c.planPad), route=[]; end
end

function p=makeTrajectory(c,route,goal,optimized)
p.raw=route; p.goal=goal; p.optimized=optimized; p.lambda=0;
if ~optimized
    p.xy=densify(route,.14); p.duration=NaN; return
end
ref=densify(route,c.spacing);
% 课程二次平滑，固定端点。若切入膨胀区域则逐次减半，最后复核原折线。
n=size(ref,1)-2; e=ones(n,1);
for weight=[c.lambda*2.^(-(0:10)) 0]
    a=weight/(c.dt/4)^2;
    A=spdiags([-a*e (1+2*a)*e -a*e],-1:1,n,n);
    rhs=ref(2:end-1,:); rhs(1,:)=rhs(1,:)+a*ref(1,:); rhs(end,:)=rhs(end,:)+a*ref(end,:);
    q=[ref(1,:); A\rhs; ref(end,:)];
    if ddnav.free(q,c,c.smoothPad), break; end
end
assert(ddnav.free(q,c,c.smoothPad),'优化后无法保持净空，停止。');
p.xy=q; p.lambda=weight;
% 弧长时间参数化。弯道按曲率限速，前后两遍约束加减速，首尾速度为零。
ds=vecnorm(diff(q),2,2); assert(all(ds>1e-8),'轨迹含重合点。');
p.s=[0;cumsum(ds)];
ang=unwrap(atan2(diff(q(:,2)),diff(q(:,1))));
p.angle=[ang(1);(ang(1:end-1)+ang(2:end))/2;ang(end)];
p.curve=gradient(p.angle,p.s);
u=min(c.cruise,0.55*c.maxW./max(abs(p.curve),1e-8));
u([1 end])=0;
for j=2:numel(u), u(j)=min(u(j),sqrt(u(j-1)^2+2*c.accel*ds(j-1))); end
for j=numel(u)-1:-1:1, u(j)=min(u(j),sqrt(u(j+1)^2+2*c.accel*ds(j))); end
p.speed=u; p.time=[0;cumsum(2*ds./(u(1:end-1)+u(2:end)))];
p.duration=p.time(end);
assert(isfinite(p.duration) && p.duration<c.timeout-5,'参考时间过长，请检查路径及限速。');
end

function node=connectNode(point,X,Y,blocked,c)
idx=find(~blocked);
[~,order]=sort((X(idx)-point(1)).^2+(Y(idx)-point(2)).^2);
for k=1:numel(order)
    j=idx(order(k)); q=[X(j) Y(j)];
    if norm(point-q)>.16, break; end
    if ddnav.free([point;q],c,c.planPad)
        [i1,i2]=ind2sub(size(X),j); node=[i1 i2]; return
    end
end
error('起点或终点附近找不到可连接的安全栅格。');
end

function p=densify(route,spacing)
p=route(1,:);
for k=2:size(route,1)
    d=route(k,:)-route(k-1,:); m=max(1,ceil(norm(d)/spacing));
    p=[p;route(k-1,:)+(1:m)'/m*d]; %#ok<AGROW>
end
end
