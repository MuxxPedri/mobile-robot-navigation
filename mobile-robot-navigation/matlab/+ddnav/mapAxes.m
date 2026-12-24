function lines=mapAxes(a,c,p)
% 水平轴 y 向左，竖轴 x 向上。边界和所有障碍物均取自当前配置。
hold(a,'on'); axis(a,'equal'); xlim(a,c.field([2 4])); ylim(a,c.field([1 3]));
set(a,'XDir','reverse','Box','on','Layer','top','FontSize',10,'Color','w');
xlabel(a,'y (m)   左为正'); ylabel(a,'x (m)   上为正'); grid(a,'on');
if ~isempty(c.corner), fillBox(a,c.corner,[.83 .86 .9]); end
for k=1:size(c.paper,1)
    s=c.paper(k,:); h=c.paperSize/2;
    % 按圆形车体与障碍物的欧氏净空，绘制平滑轨迹检查使用的圆角膨胀区。
    r=c.radius+c.smoothPad;
    dim=2*(h+r);
    rectangle(a,'Position',[s(2)-h(2)-r s(1)-h(1)-r dim(2) dim(1)],...
        'Curvature',2*r./dim([2 1]),'LineStyle',':','EdgeColor',[.78 .50 .29],'LineWidth',.9);
end
for k=1:size(c.paper,1)
    s=c.paper(k,:); h=c.paperSize/2;
    fillBox(a,[s-h s+h],[.86 .42 .12]);
    text(a,s(2),s(1),num2str(k),'FontName','Arial','FontSize',11,'FontWeight','bold',...
        'Color','w','HorizontalAlignment','center');
end
fork=isfield(p,'selected') && p.selected>0;
if fork && isfinite(p.distances(3-p.selected))
    alt=p.options{3-p.selected}.raw;
    lines(1)=plot(a,alt(:,2),alt(:,1),'--','Color',[.52 .29 .70],'LineWidth',1.9,'DisplayName','备选路线');
else
    lines(1)=plot(a,p.raw(:,2),p.raw(:,1),'--o','Color',[.35 .39 .48],'LineWidth',1.45,...
        'MarkerSize',4,'MarkerFaceColor','w','DisplayName','离散路径');
end
lines(2)=plot(a,p.xy(:,2),p.xy(:,1),'-','Color',[.02 .32 .79],'LineWidth',2.5,'DisplayName','选定路线');
if fork
    for j=1:2
        if ~isfinite(p.distances(j)), continue; end
        color=[.52 .29 .70]; if j==p.selected, color=[.02 .32 .79]; end
        m=p.midpoints(j,:);
        plot(a,m(2),m(1),'o','MarkerSize',16,'MarkerFaceColor',color,'MarkerEdgeColor','w');
        text(a,m(2),m(1),char(64+j),'FontWeight','bold','FontSize',10,'Color','w','HorizontalAlignment','center');
    end
end
for k=[1 size(p.xy,1)]
    point=p.xy(k,:); letter='S'; color=[.04 .49 .33];
    if k~=1, letter='G'; color=[.09 .22 .43]; end
    plot(a,point(2),point(1),'o','MarkerSize',16,'MarkerFaceColor',color,'MarkerEdgeColor','w');
    text(a,point(2),point(1),letter,'FontWeight','bold','FontSize',10,'Color','w','HorizontalAlignment','center');
end
end

function fillBox(a,b,color)
rectangle(a,'Position',[b(2) b(1) b(4)-b(2) b(3)-b(1)],'EdgeColor','none','FaceColor',color);
end
