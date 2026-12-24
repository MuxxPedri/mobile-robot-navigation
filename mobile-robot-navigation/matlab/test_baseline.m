function test_baseline
% 纯离线自测，包含伪造的本地 PoseStamped 数值和停止回调。不会调用任何 ROS 函数。
c=ddnav.defaults;
former=path; restore=onCleanup(@() path(former));
addpath(fullfile(fileparts(mfilename('fullpath')),'RoutePlanning','improved'));
msg.Pose.Position=struct('X',.6,'Y',2.1,'Z',0);
msg.Pose.Orientation=struct('W',cos(.2),'X',0,'Y',0,'Z',sin(.2));
msg.Header.Stamp=struct('Sec',uint32(10),'Nsec',uint32(250000000));
[state,t]=ddnav.decodePose(msg);
assert(norm(state-[.6;2.1;.4])<1e-9 && t==10.25);
msg.Pose.Orientation.W=0; expectError(@()ddnav.decodePose(msg));
assert(~ddnav.free(c.paper(1,:),c,0) && ~ddnav.free([2.3 2.6],c,0));
assert(~ddnav.free([.6 .6],c,0) && ~ddnav.free([.2 .2],c,0));
assert(ddnav.free(c.start,c,c.planPad) && ddnav.free(c.goal,c,c.planPad));
assert(~ddnav.free([c.start;c.goal],c,c.planPad));
expectError(@()ddnav.plan(c,c.start,c.paper(4,:),true));
expectError(@()ddnav.plan(c,c.start,[.3 -.1],true));
expectError(@()TrajPlanner('r'));
% 直线穿过纸张、擦边和圆角余量。只验证端点会漏掉中间穿越。
unit=c; unit.paper=[1.8 1.8];
assert(~ddnav.free([1.8 2.3;1.8 1.3],unit,.05));
assert(~ddnav.free([1.8 1.8+.105+.18+.05],unit,.05));
corner=unit.paper+unit.paperSize/2;
[ok,gap]=ddnav.free(corner+[.2 .2],unit,.09);
assert(ok && abs(gap-(hypot(.2,.2)-unit.radius))<1e-9);
assert(~ddnav.free(corner+[.18 .18],unit,.09));
% 两个通道都能走，比较分段规划路程。改变终点后应能改选 A。
dual=ddnav.plan(c,c.start,c.goal,true);
assert(dual.selected==2 && all(isfinite(dual.distances)) && dual.distances(2)<dual.distances(1));
for k=1:2
    q=dual.options{k};
    assert(min(vecnorm(q.raw-dual.midpoints(k,:),2,2))<1e-9);
    assert(abs(sum(vecnorm(diff(q.raw),2,2))-dual.distances(k))<1e-9);
    assert(ddnav.free(q.xy,c,c.smoothPad));
    [outcome,status]=ddnav.follow(c,q,[c.start 0]',[]);
    assert(strcmp(status,'arrived') && outcome.goal_error_m(end)<=c.tol && outcome.time_s(end)>=q.duration);
end
alt=ddnav.plan(c,c.start,[1.70 2.30],true);
assert(alt.selected==1 && alt.distances(1)<alt.distances(2));
for k=1:2
    closed=c; closed.paper(4,:)=[1 1]*(2.4-.35*k);
    bypass=ddnav.plan(closed,c.start,c.goal,true);
    assert(bypass.selected==3-k && isinf(bypass.distances(k)));
end
% 改变起点、初始航向和目标，验证离散与优化两条控制链的实际限幅与停车行为。
cases=[c.start c.goal 0; c.start+[.025 -.03] c.goal .18;...
       c.start+[-.04 .02] [2.10 .40] -.25; c.goal c.start pi/2];
for k=1:size(cases,1)
    a=cases(k,1:2); b=cases(k,3:4);
    for opt=[false true]
        p=ddnav.plan(c,a,b,opt);
        assert(ddnav.free(p.xy,c,c.smoothPad) && norm(p.xy(end,:)-b)<1e-8);
        if opt
            assert(all(diff(p.time)>0) && max(p.speed)<=c.cruise+1e-9 && all(p.speed([1 end])==0));
            assert(all(abs(diff(p.speed)./diff(p.time))<=c.accel+1e-8));
        end
        [L,why]=ddnav.follow(c,p,[a cases(k,5)]',[]);
        assert(strcmp(why,'arrived'),'Case %d, opt=%d failed: %s',k,opt,why);
        assert(L.goal_error_m(end)<=c.tol && L.w_radps(end)==0 && L.v_mps(end)==0);
        assert(max(abs(L.w_radps))<=c.maxW+1e-9 && max(abs(L.v_mps))<=c.maxV+1e-9);
        assert(ddnav.free([L.x_m L.y_m],c,c.stopPad));
        fprintf('case=%d optimized=%d T=%.2f final=%.4f maxCrossTrack=%.4f\n',k,opt,L.time_s(end),L.goal_error_m(end),max(L.path_error_m));
    end
end
% 模拟现场停止、动捕冻结、失联和跳变。仅在本地记录调用次数，无 ROS 对象。
p=ddnav.plan(c,c.start,c.goal,true);
f=figure('Visible','off'); clean=onCleanup(@() close(f));
io.fig=f; io.stamp=1; io.send=@sendMock; io.stop=@stopMock;
s=[c.start 0]';
for mode=1:5
    sent=0; stopped=0; reads=0; setappdata(f,'stopRequested',mode==1);
    io.read=@readMock;
    [~,reason]=ddnav.follow(c,p,s,io);
    assert(~strcmp(reason,'arrived') && stopped==1 && sent==double(mode==5),'停止回调自测失败。');
end
disp('DDNAV_OFFLINE_CHECKS_PASS');
    function [q,stamp]=readMock
        reads=reads+1; q=s; stamp=1+.1*reads;
        if mode==2, stamp=1; end
        if mode==3 || (mode==5 && reads>1), error('mock timeout'); end
        if mode==4, q(1)=q(1)+.5; end
    end
    function sendMock(~,~)
        sent=sent+1;
    end
    function stopMock()
        stopped=stopped+1;
    end
end

function expectError(callback)
failed=false;
try, callback(); catch, failed=true; end
assert(failed,'本应拒绝该输入。');
end
