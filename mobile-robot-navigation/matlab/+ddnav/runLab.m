function result=runLab(mode,goal,optimized,direct)
% 显式选择 robot 才允许创建速度发布器。preview 不读取本机配置。
assert((ischar(mode)&&isrow(mode)) || (isstring(mode)&&isscalar(mode)),'请选择单个运行模式。');
mode=char(mode);
assert(any(strcmp(mode,{'preview','local','check','robot'})),'请选择 preview、local、check 或 robot。');
c=ddnav.defaults();
home=fullfile(c.root,'matlab');
prior=path; restore=onCleanup(@() path(prior));
planner=fullfile(home,'RoutePlanning','improved'); addpath(planner);
for item={'getPose','controller','theta_search','grid_visible'}
    name=item{1}; base=home;
    if ismember(name,{'theta_search','grid_visible'}), base=planner; end
    assert(strcmpi(which(name),fullfile(base,[name '.m'])),'同名函数 %s 冲突，请将 MATLAB 当前目录切到仓库的 matlab 文件夹。',name);
end
if ~strcmp(mode,'preview'), c=ddnav.localConfig(c,mode); end
c.direct=direct;
custom=~isempty(goal);
if ~custom
    goal=c.goal;
    if direct && strcmp(mode,'preview'), goal=[2.10 .40]; end
end
validateattributes(goal,{'numeric'},{'finite','real','vector','numel',2});
goal=double(goal(:))';
if any(strcmp(mode,{'preview','local'}))
    state=[c.start c.initialYaw]';
    p=ddnav.plan(c,c.start,goal,optimized);
    [log,reason]=ddnav.follow(c,p,state,[]);
    assert(strcmp(reason,'arrived'),'离线预演未通过，%s',reason);
    result=ddnav.report(c,p,log,reason,false);
    return
end
result=ddnav.rosLab(c,mode,goal,custom,optimized);
end
