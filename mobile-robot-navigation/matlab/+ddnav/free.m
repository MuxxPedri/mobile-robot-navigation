function [ok,gap] = free(p,c,pad)
% 对圆形车体使用欧氏净空。gap 是车身边缘到障碍物或禁区的最小距离（米）。
% 线段与矩形相交时距离为零，否则最短距离必涉及线段端点或矩形顶点。
ok=false; gap=-inf;
if isempty(p) || size(p,2)~=2 || ~all(isfinite(p),'all'), return; end
wall=min([p-c.white(1:2),c.white(3:4)-p],[],'all');
if size(p,1)==1, p=[p;p]; end
b=[c.corner;c.paper-c.paperSize/2 c.paper+c.paperSize/2];
if isempty(b), gap=wall-c.radius; ok=gap>pad+1e-10; return; end
x=p(1:end-1,1); y=p(1:end-1,2); dx=diff(p(:,1)); dy=diff(p(:,2));
xl=b(:,1)'; yl=b(:,2)'; xh=b(:,3)'; yh=b(:,4)';
[tx,ux]=interval(x,dx,xl,xh); [ty,uy]=interval(y,dy,yl,yh);
if any(max(tx,ty)<=min(ux,uy),'all'), gap=-c.radius; return; end
ex=max(0,max(xl-p(:,1),p(:,1)-xh));
ey=max(0,max(yl-p(:,2),p(:,2)-yh));
d2=min(ex.^2+ey.^2,[],'all');
len2=max(dx.^2+dy.^2,realmin);
for i=[1 3]
    for j=[2 4]
        % 每个顶点向每条线段投影，参数限制在 [0,1]。
        vx=b(:,i)'-x; vy=b(:,j)'-y;
        f=min(1,max(0,(vx.*dx+vy.*dy)./len2));
        d2=min(d2,min((vx-f.*dx).^2+(vy-f.*dy).^2,[],'all'));
    end
end
gap=min(wall,sqrt(d2))-c.radius;
ok=gap>pad+1e-10;
end

function [t0,t1]=interval(x,d,lo,hi)
flat=d==0; d(flat)=1;
a=(lo-x)./d; b=(hi-x)./d;
t0=max(0,min(a,b)); t1=min(1,max(a,b));
t0(flat,:)=0; t1(flat,:)=1;
t0(flat & (x<lo | x>hi))=inf;
end
