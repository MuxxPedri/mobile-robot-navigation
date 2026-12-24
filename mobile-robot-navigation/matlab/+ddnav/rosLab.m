function result=rosLab(c,mode,goal,custom,optimized)
% 按本机私有配置建立 ROS 1 连接。仅 robot 且明确确认后发布。
result=[];
for f={'rosinit','rosshutdown','rossubscriber','rospublisher','rosmessage'}
    assert(~isempty(which(f{1})),'缺少 %s，请核对本机 MATLAB 工具箱。',f{1});
end
assert(any(strcmp(mode,{'check','robot'})),'无效的 ROS 模式。');
assert(strcmp(mode,'check') || c.enableMotion,'本地配置未启用运动。');
ip=c.localIP;
fprintf('目标设备 %s   ROS master %s   本机 %s\n',c.robotName,c.master,ip);
fprintf('定位话题 %s   速度话题 %s\n',c.poseTopic,c.cmdTopic);
oldMaster=getenv('ROS_MASTER_URI'); oldIP=getenv('ROS_IP');
env=onCleanup(@() restoreEnvironment(oldMaster,oldIP));
setenv('ROS_MASTER_URI',c.master); setenv('ROS_IP',ip);
rosinit;
disconnect=onCleanup(@() rosshutdown);
sub=rossubscriber(c.poseTopic,'geometry_msgs/PoseStamped','DataFormat','struct','BufferSize',1);
fprintf('读取 %s\n',c.poseTopic);
[initial,stamp]=ddnav.readPose(sub,10);
[state,stamp2]=ddnav.readPose(sub,1);
assert(stamp2>stamp && norm(initial(1:2)-state(1:2))<.03,'请保持车体静止，并检查动捕时间戳。');
printPose(state);
fprintf('图上方为 +x，左方为 +y。默认起点 [%.2f %.2f]，配置起始航向 %.1f°。\n',c.start(1),c.start(2),rad2deg(c.initialYaw));
if strcmp(mode,'check')
    result=state; fprintf('只读检查完成。没有创建速度发布器。\n'); return
end
if custom, fprintf('采用显式目标 [%.3f %.3f] m。\n',goal); end
assert(norm(state(1:2)'-c.start)<.10,'实测起点与 S 相差超过 10 cm，请调整车位或核对动捕坐标。');
delta=state(3)-c.initialYaw;
assert(abs(atan2(sin(delta),cos(delta)))<pi/6,'实测航向与配置偏差过大。');
p=ddnav.plan(c,state(1:2)',goal,optimized);
fprintf('分叉比较  %s\n',ddnav.choiceText(p));
[sim,precheck]=ddnav.follow(c,p,state,[]);
assert(strcmp(precheck,'arrived'),'当前起点的离线预演未通过，取消发车。%s',precheck);
fprintf('离线预演 %.1f s，目标 [%.2f %.2f] m，实际平滑权重 %.5g。\n',sim.time_s(end),goal,p.lambda);
if ~isfolder(c.logs), mkdir(c.logs); end
fig=figure('Name',[c.robotName ' | 发车前核对地图，关闭窗口可请求停车'],...
    'Color','w','NumberTitle','off','Position',[120 100 780 630]);
setappdata(fig,'stopRequested',false);
a=axes(fig,'Position',[.12 .20 .78 .69]); ddnav.mapAxes(a,c,p);
title(a,{[c.robotName '  |  请核对实测起点、目标与全部障碍物'],ddnav.choiceText(p)},'Interpreter','none');
uicontrol(fig,'Style','pushbutton','String',['停止 ' c.robotName],'Units','normalized',...
    'Position',[.33 .015 .34 .08],'FontSize',14,'FontWeight','bold','ForegroundColor','w',...
    'BackgroundColor',[.76 .13 .11],'Callback',@(~,~)setappdata(fig,'stopRequested',true));
drawnow;
fprintf('速度话题 %s。请确认控制权、地图与现场环境。\n',c.cmdTopic);
token=['GO ' c.robotName];
if ~strcmp(strtrim(input(['输入 ' token ' 开始，回车取消 > '],'s')),token) || ~isgraphics(fig) || getappdata(fig,'stopRequested')
    if isgraphics(fig), close(fig); end
    fprintf('已取消，未发送速度。\n'); return
end
pub=rospublisher(c.cmdTopic,'geometry_msgs/Twist','DataFormat','struct','IsLatching',false);
wait=tic;
while pub.NumSubscribers==0 && toc(wait)<5, pause(.05); end
assert(pub.NumSubscribers>0,'底盘未订阅速度话题，取消发车。');
[fresh,latest]=ddnav.readPose(sub,.4);
assert(latest>stamp2 && norm(fresh(1:2)-state(1:2))<.035 && ...
    abs(atan2(sin(fresh(3)-state(3)),cos(fresh(3)-state(3))))<.15,'确认期间车体移动或动捕未更新，请重新规划。');
assert(isgraphics(fig) && ~getappdata(fig,'stopRequested'),'已请求停止。');
[log,reason]=drive(pub,sub,fig,c,p,fresh,latest);
if isgraphics(fig), close(fig); end
result=ddnav.report(c,p,log,reason,true);
if ~strcmp(reason,'arrived'), warning('已请求停车，未到达终点。%s',reason); end
end

function [log,reason]=drive(pub,sub,fig,c,p,state,stamp)
% 独立作用域确保先停车再释放外层 ROS 节点，异常和 Ctrl+C 时也执行清理。
guard=onCleanup(@() stopRobot(pub));
cmd=rosmessage(pub);
io.fig=fig;
io.stamp=stamp;
io.read=@() ddnav.readPose(sub,.30);
io.send=@(v,w) transmit(pub,cmd,v,w);
io.stop=@() stopRobot(pub);
[log,reason]=ddnav.follow(c,p,state,io);
end

function transmit(pub,cmd,v,w)
assert(pub.NumSubscribers>0,'底盘订阅已断开。');
cmd.Linear.X=v; cmd.Angular.Z=w;
send(pub,cmd);
end

function stopRobot(pub)
try
    cmd=rosmessage(pub); cmd.Linear.X=0; cmd.Angular.Z=0;
    for k=1:3, send(pub,cmd); pause(.035); end
    if pub.NumSubscribers==0, warning('底盘连接已丢失，请立刻现场确认停车。'); end
catch err
    warning('零速指令未能确认发出，请立刻现场停车。%s',err.message);
end
end

function printPose(state)
fprintf('实测 x = %.3f m，y = %.3f m，航向 = %.1f°。\n',state(1),state(2),rad2deg(state(3)));
end

function restoreEnvironment(master,ip)
setenv('ROS_MASTER_URI',master); setenv('ROS_IP',ip);
end
