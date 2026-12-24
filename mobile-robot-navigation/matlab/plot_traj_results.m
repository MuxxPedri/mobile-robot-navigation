function plot_traj_results(out)
% 可用已计算的 trajectories.mat 单独重绘实验图。
if nargin==0
    out = fullfile(fileparts(fileparts(mfilename('fullpath'))),'outputs','trajectory');
end
s = load(fullfile(out,'trajectories.mat'));
coursePlot(s,out);
rrtPlot(s,out);
end

function coursePlot(s,out)
f = canvas(1380,815);
label(f,[.035 .91 .92 .08],'轨迹平滑参数对绕障路径的影响',20);
colors = [.41 .46 .52; .00 .55 .48; .48 .32 .70; .00 .31 .72; .88 .46 .04; .77 .14 .18];
for j = 1:2
    x = .035 + (j-1)*.49;
    if j==1
        T = s.L; P = s.pathsL; values = T.Lambda;
        heading = '改变平滑权重 λ     /     固定 dt = 0.02 s'; first = 'λ';
    else
        T = [s.L(1,:);s.D]; P = [{s.ref};s.pathsD]; values = T.dt_s;
        heading = '改变时间间隔 dt     /     固定 λ = 0.002'; first = 'dt (s)';
    end
    label(f,[x .847 .44 .056],heading,13);
    a = axes(f,'Position',[x+.036 .47 .398 .36]); style(a);
    axis(a,'equal'); xlim(a,[-.1 3.1]); ylim(a,[-.1 1.62]);
    xticks(a,0:.5:3); yticks(a,0:.5:1.5);
    xlabel(a,'x (m)'); ylabel(a,'y (m)');
    rect(a,s.box,[.88 .90 .93],[.52 .57 .64]);
    text(a,1.5,.53,'障碍物','HorizontalAlignment','center','Color',[.27 .31 .37],'FontSize',11);
    for k = [1 2 3 5 6 4]
        p = P{k}; lineStyle = '-';
        if k==1, lineStyle = '--'; end
        plot(a,p(:,1),p(:,2),lineStyle,'Color',colors(k,:),'LineWidth',1.8+.8*(k==4));
    end
    plot(a,s.ref([1 end],1),s.ref([1 end],2),'o','MarkerFaceColor','w',...
        'MarkerEdgeColor',[.12 .19 .28],'LineWidth',1.6,'MarkerSize',6);
    t = axes(f,'Position',[x .042 .445 .34],'XLim',[0 1],'YLim',[0 7.3],'Visible','off');
    hold(t,'on'); cols = [.164 .365 .585 .792 .945];
    heads = {first,'最大转角','最大偏差 (m)','最小间距 (m)','碰撞'};
    for c = 1:5
        cellText(t,cols(c),6.78,heads{c},[.22 .29 .36],'bold');
    end
    for k = 1:6
        y = 6.74-k;
        if k==4
            rectangle(t,'Position',[0 y-.48 1 .96],'FaceColor',[.92 .96 1],'EdgeColor','none');
        end
        plot(t,[0 1],[y+.5 y+.5],'-','Color',[.84 .87 .90],'LineWidth',.7);
        ls = '-'; val = sprintf('%g',values(k));
        if k==1, ls = '--'; val = '原折线'; end
        plot(t,[.01 .082],[y y],ls,'Color',colors(k,:),'LineWidth',2.2);
        status = '否'; if T.Collision(k), status = '是'; end
        fields = {val,sprintf('%.2f°',T.MaxTurn_deg(k)),sprintf('%.3f',T.MaxDeviation(k)),...
                  sprintf('%.3f',T.MinGap(k)),status};
        for c = 1:5
            color = [.12 .19 .28]; weight = 'normal';
            if k==4, color = colors(4,:); weight = 'bold'; end
            if c==5 && T.Collision(k), color = colors(6,:); weight = 'bold'; end
            cellText(t,cols(c),y,fields{c},color,weight);
        end
    end
end
savePlot(f,out,'parameter_comparison.png');
end

function cellText(a,x,y,str,color,weight)
text(a,x,y,str,'FontSize',10.5,'Color',color,'HorizontalAlignment','center',...
    'FontWeight',weight,'Interpreter','none');
end

function rrtPlot(s,out)
f = canvas(1330,825);
T = s.R; z = s.chosen;
label(f,[.03 .92 .94 .07],'RRT 路径优化前后对比',20);
summary = sprintf('路径长度   %.2f → %.2f 像素       最大相邻转角   %.2f° → %.2f°       最小障碍间距   %.2f → %.2f 像素',...
    T.Length(1),T.Length(z),T.MaxTurn_deg(1),T.MaxTurn_deg(z),T.MinGap(1),T.MinGap(z));
label(f,[.03 .862 .95 .055],summary,12);
views = [-17 817 -17 817; 143 395 228 337; 424 676 505 614];
positions = [.068 .100 .445 .717; .578 .527 .392 .29; .578 .100 .392 .29];
captions = {'A   左侧障碍物上方的绕行轨迹','B   右下方的连续转弯'};
for j = 1:3
    a = axes(f,'Position',positions(j,:)); style(a);
    axis(a,'equal'); axis(a,views(j,:)); a.YDir = 'reverse';
    xlabel(a,'x (像素)'); ylabel(a,'y (像素)');
    if j==1, xticks(a,0:100:800); yticks(a,0:100:800); end
    for b = 1:size(s.boxes,1)
        rect(a,s.boxes(b,:),[.80 .84 .88],[.40 .47 .55]);
    end
    p = s.raw; q = s.rrtOpt;
    orig = plot(a,p(:,1),p(:,2),'--o','Color',[.82 .32 .06],'MarkerFaceColor','w',...
        'MarkerSize',3.3+2*(j>1),'LineWidth',1.5+.4*(j>1));
    opt = plot(a,q(:,1),q(:,2),'-','Color',[.00 .32 .72],'LineWidth',2.4+.4*(j>1));
    if j==1
        for k = 2:3
            v = views(k,:);
            rectangle(a,'Position',[v(1) v(3) v(2)-v(1) v(4)-v(3)],'LineStyle',':',...
                'LineWidth',1.6,'EdgeColor',[.20 .27 .35]);
            text(a,v(2)+9,v(3)+3,char('A'+k-2),'FontWeight','bold','FontSize',13,'Color',[.15 .21 .30]);
        end
        plot(a,1,1,'o','MarkerFaceColor',[.05 .57 .36],'MarkerEdgeColor','w','MarkerSize',10);
        plot(a,700,700,'d','MarkerFaceColor',[.15 .20 .30],'MarkerEdgeColor','w','MarkerSize',10);
        text(a,30,7,'起点','FontSize',11); text(a,718,706,'终点','FontSize',11);
        legend(a,[orig opt],{'原始 RRT 折线','优化轨迹'},'Location','southwest',...
            'FontSize',11,'Box','off','Color','none');
    else
        title(a,captions{j-1},'FontSize',12,'FontWeight','bold','Color',[.10 .18 .29]);
    end
end
savePlot(f,out,'rrt_optimization.png');
end

function rect(a,b,fc,ec)
rectangle(a,'Position',[b(1:2),b(3:4)-b(1:2)],'FaceColor',fc,'EdgeColor',ec,'LineWidth',1);
end

function f = canvas(w,h)
f = figure('Visible','off','Color','white','Position',[30 40 w h],'NumberTitle','off');
if exist('theme','file'), theme(f,'light'); end
set(f,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei',...
    'DefaultAxesFontSize',10,'DefaultTextColor',[.12 .19 .28]);
end

function style(a)
hold(a,'on'); grid(a,'on'); box(a,'on');
set(a,'Color','w','GridColor',[.45 .53 .63],'GridAlpha',.19,'XColor',[.26 .32 .41],...
    'YColor',[.26 .32 .41],'TickDir','out','TickLength',[.006 .006]);
end

function label(f,pos,str,sz)
annotation(f,'textbox',pos,'String',str,'Interpreter','none','FitBoxToText','off',...
    'FontName','Microsoft YaHei','FontSize',sz,'FontWeight','bold','Color',[.09 .18 .30],...
    'EdgeColor','none','VerticalAlignment','middle','Margin',0);
end

function savePlot(f,out,name)
drawnow;
if verLessThan('matlab','25.1')
    exportgraphics(f,fullfile(out,name),'Resolution',150,'BackgroundColor','white');
else
    exportgraphics(f,fullfile(out,name),'Resolution',150,'BackgroundColor','white','Padding','figure');
end
close(f);
end
