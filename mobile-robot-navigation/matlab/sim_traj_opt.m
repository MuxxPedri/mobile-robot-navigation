% 轨迹优化实验：对一条已规划的绕障折线做固定端点的平滑。
clearvars;

lambda = 0.002;       % 平滑项权重，可调
dt = 0.02;           % 时间间隔，可调


sampleRefinement = 4; % 每个原采样间隔再细分为几段，可填1-8
playbackDuration = 5; % 两条轨迹各用多少秒播完，仅影响显示
playAnimation = true;
validateattributes(lambda, {'numeric'}, {'real', 'finite', 'scalar', 'nonnegative'});
validateattributes(dt, {'numeric'}, {'real', 'finite', 'scalar', 'positive'});
validateattributes(sampleRefinement, {'numeric'}, {'real', 'finite', 'scalar', 'integer', 'positive'});
validateattributes(playbackDuration, {'numeric'}, {'real', 'finite', 'scalar', 'positive'});

% 在同一规划折线上加密采样，同时按相同比例缩短离散时间步长。
sampleSpacing = 0.25 / sampleRefinement;
sampleDt = dt / sampleRefinement;
waypoints = [0, 0; 0.75, 0; 0.75, 1.50; 2.25, 1.50; 2.25, 0.75; 3, 0.75];
Xref = waypoints(1, :);
for i = 1:size(waypoints, 1)-1
    delta = waypoints(i+1, :) - waypoints(i, :);
    segmentCount = max(1, round(norm(delta) / sampleSpacing));
    Xref = [Xref; waypoints(i, :) + ((1:segmentCount).' / segmentCount) * delta]; %#ok<AGROW>
end

% 讲义目标函数，使用加密后的时间步长 sampleDt。
% J = sum(||x_k - x_ref_k||^2) + lambda * sum(||(x_(k+1)-x_k)/sampleDt||^2)
% 固定首尾点，对中间点求导。矩阵同时作用于 x、y 两列。
n = size(Xref, 1) - 2;
a = lambda / sampleDt^2;
e = ones(n, 1);
A = spdiags([-a*e, (1+2*a)*e, -a*e], -1:1, n, n);
rhs = Xref(2:end-1, :);
rhs(1, :) = rhs(1, :) + a * Xref(1, :);
rhs(end, :) = rhs(end, :) + a * Xref(end, :);
Xopt = [Xref(1, :); A \ rhs; Xref(end, :)];

% 检查相邻点连成的整段轨迹。障碍碰撞是独立检查项。
lower = [1.15, 0.10];
upper = [1.85, 1.22];
clearPath = true;
for i = 1:size(Xopt, 1)-1
    if hitsRectangle(Xopt(i, :), Xopt(i+1, :), lower, upper)
        clearPath = false;
        break;
    end
end

speedCostRef = sum(sum((diff(Xref) / sampleDt).^2));
speedCostOpt = sum(sum((diff(Xopt) / sampleDt).^2));
deviation = sqrt(sum((Xopt - Xref).^2, 2));
fprintf('采样点 %d 个，lambda = %.4g，差分速度平方和 %.2f → %.2f，最大参考点偏差 %.3f m。\n', ...
    size(Xref, 1), lambda, speedCostRef, speedCostOpt, max(deviation));
if clearPath
    status = '轨迹线段通过矩形障碍检查';
else
    status = '优化轨迹与矩形障碍相交';
end
fprintf('%s。\n', status);

fig = figure('Name', '轨迹优化仿真', 'NumberTitle', 'off', 'Color', 'w');
ax = axes('Parent', fig);
hold(ax, 'on');
axis(ax, 'equal');
grid(ax, 'on');
xlabel(ax, 'x (m)');
ylabel(ax, 'y (m)');
title(ax, sprintf('\\lambda = %g，%s', lambda, status));
xlim(ax, [-0.2, 3.2]);
ylim(ax, [-0.2, 1.7]);

rectangle('Parent', ax, 'Position', [lower, upper-lower], ...
    'FaceColor', [0.88, 0.89, 0.91], 'EdgeColor', [0.45, 0.49, 0.55]);
text(ax, mean([lower(1), upper(1)]), mean([lower(2), upper(2)]), ...
    '障碍物', 'HorizontalAlignment', 'center');
original = plot(ax, Xref(:, 1), Xref(:, 2), '--', 'Color', [0.40, 0.44, 0.50], ...
    'LineWidth', 1.4, 'DisplayName', '规划折线');
optimized = plot(ax, Xopt(:, 1), Xopt(:, 2), '-', 'Color', [0.05, 0.39, 0.74], ...
    'LineWidth', 2, 'DisplayName', '优化轨迹');
plot(ax, waypoints(1, 1), waypoints(1, 2), 'ko', 'HandleVisibility', 'off');
plot(ax, waypoints(end, 1), waypoints(end, 2), 'k+', 'HandleVisibility', 'off');
legend(ax, [original, optimized], 'Location', 'southeast');

if playAnimation
    originalPoint = plot(ax, nan, nan, 'o', 'MarkerFaceColor', [0.40, 0.44, 0.50], ...
        'MarkerEdgeColor', 'w', 'MarkerSize', 8, 'HandleVisibility', 'off');
    optimizedPoint = plot(ax, nan, nan, 'o', 'MarkerFaceColor', [0.05, 0.39, 0.74], ...
        'MarkerEdgeColor', 'w', 'MarkerSize', 8, 'HandleVisibility', 'off');
    % 线性插值只用于沿求解出的线段播放，播放时长独立于计算步长。
    pathClock = linspace(0, playbackDuration, size(Xref, 1));
    frames = linspace(0, playbackDuration, 1 + ceil(60 * playbackDuration));
    refFrames = interp1(pathClock, Xref, frames, 'linear');
    optFrames = interp1(pathClock, Xopt, frames, 'linear');
    playbackClock = tic;
    for frame = 1:numel(frames)
        pause(max(0, frames(frame) - toc(playbackClock)));
        if ~isgraphics(fig)
            break;
        end
        set(originalPoint, 'XData', refFrames(frame, 1), 'YData', refFrames(frame, 2));
        set(optimizedPoint, 'XData', optFrames(frame, 1), 'YData', optFrames(frame, 2));
        drawnow;
    end
end

function hit = hitsRectangle(p0, p1, lower, upper)
% 在线段参数 t in [0,1] 内，找是否同时满足两个坐标方向的障碍范围。
    direction = p1 - p0;
    tEnter = 0;
    tLeave = 1;
    for axisIndex = 1:2
        if direction(axisIndex) == 0
            if p0(axisIndex) < lower(axisIndex) || p0(axisIndex) > upper(axisIndex)
                hit = false;
                return;
            end
        else
            t = ([lower(axisIndex), upper(axisIndex)] - p0(axisIndex)) ...
                / direction(axisIndex);
            tEnter = max(tEnter, min(t));
            tLeave = min(tLeave, max(t));
        end
    end
    hit = tEnter <= tLeave;
end
