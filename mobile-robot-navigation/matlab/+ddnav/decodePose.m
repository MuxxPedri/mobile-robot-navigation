function [state,stamp]=decodePose(msg)
% geometry_msgs/PoseStamped，位置与地图必须在同一平面坐标系。
q=msg.Pose.Orientation;
assert(abs(norm(double([q.W q.X q.Y q.Z]))-1)<.05,'无效的动捕四元数。');
stamp=double(msg.Header.Stamp.Sec)+1e-9*double(msg.Header.Stamp.Nsec);
state=double(getPose(msg));
assert(all(isfinite(state)) && isfinite(stamp) && stamp>0,'动捕位置或时间戳无效。');
end
