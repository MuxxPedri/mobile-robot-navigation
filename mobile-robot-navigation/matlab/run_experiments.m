function run_experiments
% Re-run the seven distinct settings and export the five comparison figures.
src = fileparts(mfilename('fullpath'));
out = fullfile(fileparts(src),'outputs','control');
if ~isfolder(out), mkdir(out); end
work = tempname;
mkdir(work);
previous = pwd;
cleanup = onCleanup(@() finish(previous,work));
copyfile(fullfile(src,'controller.m'),work);
template = fileread(fullfile(src,'sim_control.m'));
cd(work);
clear controller
settings = [45 .04 2; 0 .04 2; -45 .04 2; 0 .08 2; 0 .12 2; 0 .04 1; 0 .04 4];
names = ["heading_45","heading_0","heading_minus45"];
for i = 1:size(settings,1)
    h = settings(i,1); l = settings(i,2); k = settings(i,3);
    script = regexprep(template,'(?m)^initialHeading = 45;',sprintf('initialHeading = %d;',h));
    if i > 3
        old = '[v, w] = controller(state, reference);';
        assert(contains(script,old),'Expected controller call missing');
        script = strrep(script,old,sprintf('[v, w] = controller(state, reference, [], %.12g, %.12g);',l,k));
    end
    file = fopen('sim_control.m','w','n','UTF-8');
    assert(file ~= -1); fprintf(file,'%s',script); fclose(file);
    clear sim_control
    rehash
    result = simulate();
    assert(result.heading == h && result.stopped);
    assert(max(abs(result.v))<=0.30+1e-10 && max(abs(result.w))<=1.50+1e-10);
    runs(i) = rmfield(result,'fig'); %#ok<AGROW>
    if i <= 3
        if exist('theme','file'), theme(result.fig,'light'); end
        sgtitle(result.fig,sprintf('初始航向 %d°     l = %.2f m     k = %g s^{-1}',h,l,k));
        drawnow;
        print(result.fig,fullfile(out,names(i)+".png"),'-dpng','-r165');
    end
    close(result.fig);
end
plotGroup(runs([2 4 5]),["0.04 m","0.08 m","0.12 m"], ...
    '虚拟控制点距离 l（初始航向 0°，k = 2 s^{-1}）',fullfile(out,'distance_l.png'));
plotGroup(runs([6 2 7]),["1 s^{-1}","2 s^{-1}","4 s^{-1}"], ...
    '反馈增益 k（初始航向 0°，l = 0.04 m）',fullfile(out,'gain_k.png'));
metrics = [settings,[runs.stopTime]',[runs.endError]',[runs.maxError]', ...
    [runs.peakV]',[runs.peakW]',arrayfun(@(r) min(r.v),runs)'];
summary = array2table(metrics,'VariableNames',{'heading_deg','l_m','k_per_s','stop_s', ...
    'endpoint_error_m','peak_path_error_m','peak_abs_v_mps','peak_abs_w_radps','min_v_mps'});
writetable(summary,fullfile(out,'metrics.csv'));
disp(summary);
end

function result = simulate()
% Isolate the template's clearvars in this function workspace.
sim_control;
[x,y] = getpoints(trail);
[t,e] = getpoints(errorLine);
[~,vs] = getpoints(vLine);
[~,ws] = getpoints(wLine);
result = struct('fig',fig,'heading',initialHeading,'stopped',progress>=1 && ...
    abs(v)<=linearStopSpeed && abs(w)<=angularStopSpeed,'x',x,'y',y,'t',t, ...
    'e',e,'v',vs,'w',ws,'stopTime',time,'endError',norm(position-target), ...
    'maxError',peakError,'peakV',peakV,'peakW',peakW);
end

function plotGroup(runs,labels,heading,filename)
f = figure('Color','w','Position',[75 75 1120 680]);
if exist('theme','file'), theme(f,'light'); end
layout = tiledlayout(f,2,2,'Padding','compact','TileSpacing','compact');
title(layout,heading);
ax1 = nexttile; hold(ax1,'on'); grid(ax1,'on'); axis(ax1,'equal');
plot(ax1,[-.025 .14],[-.025 .14],'k:','HandleVisibility','off');
ax2 = nexttile; hold(ax2,'on'); grid(ax2,'on');
ax3 = nexttile; hold(ax3,'on'); grid(ax3,'on');
ax4 = nexttile; hold(ax4,'on'); grid(ax4,'on');
styles = {'-','--','-.'};
for j = 1:numel(runs)
    r = runs(j);
    plot(ax1,r.x,r.y,styles{j},'LineWidth',1.7);
    plot(ax2,r.t,100*r.e,styles{j},'LineWidth',1.7);
    plot(ax3,r.t,r.v,styles{j},'LineWidth',1.7);
    plot(ax4,r.t,r.w,styles{j},'LineWidth',1.7);
end
xlim(ax1,[-.025 .14]); ylim(ax1,[-.025 .14]);
title(ax1,'起步轨迹局部放大（点线为参考路径）'); xlabel(ax1,'x (m)'); ylabel(ax1,'y (m)');
legend(ax1,labels,'Location','northwest');
title(ax2,'圆心到参考线段的距离'); xlabel(ax2,'时间 (s)'); ylabel(ax2,'路径偏差 (cm)');
title(ax3,'车体线速度'); xlabel(ax3,'时间 (s)'); ylabel(ax3,'v (m/s)');
title(ax4,'车体角速度'); xlabel(ax4,'时间 (s)'); ylabel(ax4,'\omega (rad/s)');
exportgraphics(f,filename,'Resolution',165);
close(f);
end

function finish(previous,work)
cd(previous);
clear controller sim_control
delete(fullfile(work,'controller.m'),fullfile(work,'sim_control.m'));
rmdir(work);
end
