function result = TrajPlanner(mode,goal)
% Theta*、固定端点平滑与时间轨迹跟踪。无参数仅做离线预演。
% preview 使用示例地图，local 预演本地地图，check 只读位姿，robot 需要确认。
if nargin<1, mode='preview'; end
if nargin<2, goal=[]; end
result=ddnav.runLab(mode,goal,true,false);
end
