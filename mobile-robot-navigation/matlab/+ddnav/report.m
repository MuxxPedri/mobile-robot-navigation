function result=report(c,p,log,reason,live)
tag='PathPlanner'; if p.optimized, tag='TrajPlanner'; end
if isfield(c,'direct') && c.direct, tag='PointDemo'; end
if live
    kind='实车动捕'; actual='动捕轨迹';
    out=fullfile(c.logs,[char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '_' tag]);
else
    kind='离线预演'; actual='运动学仿真';
    if norm(p.goal-c.goal)>1e-8, kind='自定义预演'; end
    out=fullfile(c.lab,[char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '_' tag]);
end
if ~isfolder(out), mkdir(out); end
% 可复查算法参数，不把网络配置或本机目录写入存档。
c=rmfield(c,intersect(fieldnames(c),{'master','localIP','poseTopic','cmdTopic','robotName','root','lab','logs'}));
save(fullfile(out,'run.mat'),'c','p','log','reason','live');
writetable(log,fullfile(out,'tracking.csv'));
if p.optimized
    route=table(p.time,p.xy(:,1),p.xy(:,2),p.speed,p.curve,'VariableNames',...
        {'time_s','x_m','y_m','speed_mps','curvature_per_m'});
else
    route=array2table(p.xy,'VariableNames',{'x_m','y_m'});
end
writetable(route,fullfile(out,'reference.csv'));
if isfield(p,'selected') && p.selected>0
    fork=table(["A";"B"],p.midpoints(:,1),p.midpoints(:,2),p.legs(:,1),p.legs(:,2),...
        p.distances,isfinite(p.distances),(1:2)'==p.selected,'VariableNames',...
        {'branch','mid_x_m','mid_y_m','start_to_mid_m','mid_to_goal_m','total_m','feasible','selected'});
    writetable(fork,fullfile(out,'branches.csv'));
end
fprintf('%s\n',ddnav.choiceText(p));
result=struct('status',reason,'directory',out,'plan',p,'data',log,'live',live);
fprintf('%s  %s  %s\n%s\n',tag,kind,reason,out);
if isempty(log), return; end
rmse=sqrt(mean(log.path_error_m.^2)); peak=max(log.path_error_m); final=log.goal_error_m(end);
fprintf('Time %.2f s | path RMS %.4f m | peak %.4f m | goal %.4f m\n',log.time_s(end),rmse,peak,final);
f=figure('Visible','off','Color','w','Position',[40 50 1270 650]);
if exist('theme','file'), theme(f,'light'); end
set(f,'DefaultTextFontName','Microsoft YaHei','DefaultAxesFontName','Microsoft YaHei');
a=axes(f,'Position',[.07 .22 .51 .65]); h=ddnav.mapAxes(a,c,p);
h(end+1)=plot(a,log.y_m,log.x_m,'-.','LineWidth',1.8,'Color',[.02 .59 .38],'DisplayName',actual);
legend(a,h,'Location','southoutside','Orientation','horizontal','Box','off');
title(a,[tag '   |   ' kind],'FontSize',15);
b=axes(f,'Position',[.64 .58 .285 .29]); hold(b,'on'); grid(b,'on');
plot(b,log.time_s,log.ref_error_m*100,'Color',[.69 .43 .16],'LineWidth',1.3);
plot(b,log.time_s,log.path_error_m*100,'Color',[.04 .36 .73],'LineWidth',1.6);
legend(b,{'到当前参考点','到参考路径'},'Box','off','Location','best');
xlabel(b,'时间 (s)'); ylabel(b,'误差 (cm)'); title(b,'车心跟踪误差');
d=axes(f,'Position',[.64 .15 .285 .29]); grid(d,'on');
yyaxis(d,'left'); plot(d,log.time_s,log.v_mps,'LineWidth',1.5); ylabel(d,'v (m/s)');
yyaxis(d,'right'); plot(d,log.time_s,log.w_radps,'LineWidth',1.4); ylabel(d,'ω (rad/s)');
title(d,'控制指令'); xlabel(d,'时间 (s)');
txt=sprintf('路径误差 RMS %.2f cm    峰值 %.2f cm    终点偏差 %.2f cm',rmse*100,peak*100,final*100);
annotation(f,'textbox',[.03 .025 .57 .06],'EdgeColor','none','HorizontalAlignment','center',...
    'FontName','Microsoft YaHei','FontSize',11,'String',txt);
annotation(f,'textbox',[.04 .92 .92 .07],'EdgeColor','none','FontName','Microsoft YaHei',...
    'FontSize',11,'Interpreter','none','String',sprintf('%s    %s    %.1f s    λ = %.4g    dt = %.3g s    l = %.3g m    k = %.3g',...
    kind,reason,log.time_s(end),p.lambda,c.dt,c.l,c.k));
if verLessThan('matlab','25.1'), padding={}; else, padding={'Padding','figure'}; end
exportgraphics(f,fullfile(out,'tracking.png'),'Resolution',145,'BackgroundColor','white',padding{:});
if live, set(f,'Visible','on'); else, close(f); end
end
