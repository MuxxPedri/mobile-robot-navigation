function [state,stamp]=readPose(sub,timeout)
[msg,ok,~]=receive(sub,timeout);
assert(ok && ~isempty(msg),'位姿超时，请检查定位节点、话题与 ROS 网络。');
[state,stamp]=ddnav.decodePose(msg);
end
