function pose=getPose(msg)
% ROS 1 geometry_msgs/PoseStamped -> [x; y; yaw]，单位 m、rad。
q=msg.Pose.Orientation;
v=double([q.W q.X q.Y q.Z]);
assert(all(isfinite(v)) && abs(norm(v)-1)<.05,'无效的位姿四元数。');
v=v/norm(v);
yaw=atan2(2*(v(1)*v(4)+v(2)*v(3)),1-2*(v(3)^2+v(4)^2));
pose=[double(msg.Pose.Position.X);double(msg.Pose.Position.Y);yaw];
end
