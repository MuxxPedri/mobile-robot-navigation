function test_config()
% 仅测试内存中的参数和消息转换，不读取实际设备配置，不连接 ROS，也不运行仿真。
c=ddnav.defaults();
assert(~c.enableMotion && ~isfield(c,'master'));
t=jsondecode(fileread(fullfile(c.root,'config','robot.example.json')));
assert(~t.enableMotion && isempty(t.master) && isempty(t.localIP));
mustReject(@() ddnav.validateConfig(c,t,'robot'));
mustReject(@() ddnav.validateConfig(c,t,'local'));
t.start=[.50 .50]; t.goal=[2.5 2.5]; t.bounds=[0 0 3 3];
t.cruise=.06; t.maxV=.1; t.maxW=.5; t.accel=.1; t.radius=.15;
a=ddnav.validateConfig(c,t,'local');
assert(~a.enableMotion && isempty(a.paper) && isempty(a.corner));
assert(ddnav.free([a.start;a.goal],a,a.planPad));
t.obstacleCenters=[1.5 1.5]; b=ddnav.validateConfig(c,t,'local');
assert(~ddnav.free([b.start;b.goal],b,b.planPad));
mustReject(@() ddnav.validateConfig(c,t,'check'));
t.robotName='sample'; t.master='http://example.invalid:11311';
t.localIP=strjoin({'192','0','2','10'},'.');
t.poseTopic='/sample/pose'; t.cmdTopic='/sample/cmd_vel';
a=ddnav.validateConfig(c,t,'check'); assert(~a.enableMotion);
mustReject(@() ddnav.validateConfig(c,t,'robot'));
t.enableMotion=true; a=ddnav.validateConfig(c,t,'robot'); assert(a.enableMotion);
t.cmdTopic=t.poseTopic; mustReject(@() ddnav.validateConfig(c,t,'robot'));
msg.Pose.Position=struct('X',.2,'Y',.3,'Z',0);
msg.Pose.Orientation=struct('W',cos(.2),'X',0,'Y',0,'Z',sin(.2));
assert(norm(getPose(msg)-[.2;.3;.4])<1e-10);
disp('CONFIG_CHECKS_PASS');
end

function mustReject(f)
try
    f();
catch
    return
end
error('预期拒绝无效参数，但检查通过。');
end
