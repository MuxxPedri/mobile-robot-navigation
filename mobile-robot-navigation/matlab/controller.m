function [v, w] = controller(state, target, targetVel, l, k)
% Virtual point l metres ahead of the axle centre; k is in 1/s.
% demo.m and sim_control.m use the two-input defaults.
    if nargin < 3 || isempty(targetVel)
        targetVel = [0; 0];
    end
    if nargin < 4, l = 0.04; end
    if nargin < 5, k = 2; end

    heading = [cos(state(3)); sin(state(3))];
    left = [-heading(2); heading(1)];
    point = [state(1); state(2)] + l * heading;
    velocity = targetVel(:) + k * (target(:) - point);
    v = heading.' * velocity;
    w = (left.' * velocity) / l;

    % Scale the two commands together to preserve the commanded curvature.
    maxV = 0.30;   % m/s, design limit
    maxW = 1.50;   % rad/s, design limit
    scale = max([1, abs(v)/maxV, abs(w)/maxW]);
    v = v / scale;
    w = w / scale;
end
