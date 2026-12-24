function result = PointDemo(mode,goal)
% 直线点到点控制，整段必须满足净空要求。无参数仅做离线预演。
% preview 使用示例地图，local 预演本地地图，check 只读位姿，robot 需要确认。
if nargin<1, mode='preview'; end
if nargin<2, goal=[]; end
result=ddnav.runLab(mode,goal,false,true);
end
