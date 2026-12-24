function [log,reason]=follow(c,p,state,io)
% 实车和离线预演共用此控制循环。io 为空时只做差速车运动学积分。
live=~isempty(io); aligned=false; refStart=0; idx=2; n=0;
clock=tic; lastTime=-inf; lastStamp=-inf; lastState=state;
if live, lastStamp=io.stamp; end
hist=zeros(ceil(c.timeout/c.period)+50,11);
reason='timeout'; noMotion=0; anchor=state; previous=[0 0];
try
    for i=1:size(hist,1)
        tick=tic;
        if live
            if ~isgraphics(io.fig) || getappdata(io.fig,'stopRequested'), reason='操作员停止'; break; end
            [state,stamp]=io.read();
            elapsed=toc(clock);
            assert(stamp>lastStamp && stamp-lastStamp<.55,'动捕时间戳停滞或跳变。');
            assert(~isfinite(lastTime) || elapsed-lastTime<.45,'控制循环中断超过 0.45 秒。');
            assert(norm(state(1:2)-lastState(1:2))<.10 && abs(wrap(state(3)-lastState(3)))<.55,'动捕位置或朝向跳变。');
            lastStamp=stamp;
        else
            elapsed=(i-1)*c.period;
        end
        if elapsed>=c.timeout, break; end
        xy=state(1:2)'; goalErr=norm(xy-p.goal);
        assert(ddnav.free([lastState(1:2)';xy],c,c.stopPad),'实测车心距离障碍或场地边界过近。');
        lateral=distanceToRoute(xy,p.xy);
        assert(lateral<c.maxError,'偏离规划路径过远。');
        if live
            if norm(xy-anchor(1:2)')>.015 || abs(wrap(state(3)-anchor(3)))>.08
                anchor=state; noMotion=0;
            elseif abs(previous(1))>.025 || abs(previous(2))>.2
                noMotion=noMotion+1;
            else
                noMotion=0;
            end
            assert(noMotion<20,'持续有运动指令但动捕位姿未变化。');
        end
        % 初始大角度偏差先原地对齐，避免倒车切角。
        if p.optimized
            heading=p.angle(1);
        else
            heading=atan2(p.xy(2,2)-p.xy(1,2),p.xy(2,1)-p.xy(1,1));
        end
        turn=wrap(heading-state(3));
        if ~aligned && abs(turn)<.10, aligned=true; refStart=elapsed; end
        tau=elapsed-refStart;
        done=goalErr<=c.tol && ((p.optimized && aligned && tau>=p.duration) || (~p.optimized && idx==size(p.xy,1)));
        if done
            ref=p.goal; v=0; w=0; reason='arrived';
        elseif ~aligned
            ref=p.xy(1,:); v=0; w=2*turn;
            assert(elapsed<12,'初始朝向对齐超时。');
        elseif p.optimized && tau<p.duration
            [ref,tangent,u,kappa]=atTime(p,tau);
            assert(norm(ref-xy)<c.maxError,'跟不上时间参考，停止本次实验。');
            % 由车心参考构造前方虚拟点的期望位置与速度，调用原控制器。
            virtual=ref+c.l*tangent;
            ff=u*(tangent+c.l*kappa*[-tangent(2) tangent(1)]);
            if ~c.feedforward, ff=[0 0]; end
            [v,w]=controller(state,virtual',ff',c.l,c.k);
            % 原地对准后的车心偏移、末端略超前时，等参考点追上，不倒车。
            ramp=c.cruise/c.accel;
            if (tau<=ramp || p.duration-tau<=ramp) && norm(ref-xy)<=c.tol
                v=max(0,v);
            end
        else
            if p.optimized
                ref=p.goal;
            else
                while idx<size(p.xy,1) && norm(p.xy(idx,:)-xy)<.075, idx=idx+1; end
                ref=p.xy(idx,:);
            end
            delta=ref-xy; dir=delta/max(norm(delta),eps);
            turn=wrap(atan2(dir(2),dir(1))-state(3));
            if abs(turn)>.90
                v=0; w=2*turn;
            else
                [v,w]=controller(state,(ref+c.l*dir)',[0;0],c.l,c.k);
            end
        end
        assert(all(isfinite([v w])),'控制器输出异常。');
        scale=max([1 abs(v)/c.maxV abs(w)/c.maxW]); v=v/scale; w=w/scale;
        assert(v>=-.01,'出现非预期倒车指令。'); v=max(v,0);
        ahead=xy+.40*v*[cos(state(3)) sin(state(3))];
        assert(ddnav.free([xy;ahead],c,c.stopPad),'前方净空不足，停止本次实验。');
        n=n+1; hist(n,:)=[elapsed state' ref v w lateral norm(ref-xy) goalErr];
        lastState=state; lastTime=elapsed; previous=[v w];
        if live
            assert(toc(tick)<.38,'本周期延时过大，取消发送。');
            if ~isgraphics(io.fig) || getappdata(io.fig,'stopRequested'), reason='操作员停止'; break; end
            io.send(v,w);
        end
        if done, break; end
        if live
            pause(max(.001,c.period-toc(tick)));
        else
            mid=state(3)+w*c.period/2;
            state=state+c.period*[v*cos(mid);v*sin(mid);w];
        end
    end
catch err
    reason=err.message;
end
if live, io.stop(); end
log=array2table(hist(1:n,:),'VariableNames',{'time_s','x_m','y_m','yaw_rad','ref_x_m','ref_y_m',...
    'v_mps','w_radps','path_error_m','ref_error_m','goal_error_m'});
end

function [xy,tangent,speed,kappa]=atTime(p,t)
j=min(find(p.time<=t,1,'last'),numel(p.time)-1);
h=t-p.time(j); dt=p.time(j+1)-p.time(j);
speed=p.speed(j)+(p.speed(j+1)-p.speed(j))*h/dt;
f=min(1,max(0,.5*(p.speed(j)+speed)*h/(p.s(j+1)-p.s(j))));
xy=p.xy(j,:)+f*(p.xy(j+1,:)-p.xy(j,:));
theta=p.angle(j)+f*(p.angle(j+1)-p.angle(j));
tangent=[cos(theta) sin(theta)];
kappa=p.curve(j)+f*(p.curve(j+1)-p.curve(j));
end

function d=distanceToRoute(xy,q)
v=diff(q); diff0=xy-q(1:end-1,:);
u=max(0,min(1,sum(diff0.*v,2)./max(sum(v.^2,2),eps)));
d=min(vecnorm(diff0-v.*u,2,2));
end

function x=wrap(x)
x=atan2(sin(x),cos(x));
end
