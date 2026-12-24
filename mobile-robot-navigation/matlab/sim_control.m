% 差速小车直线跟踪仿真。填写初始航向后运行本脚本。
clearvars;

initialHeading = 45;     % 初始航向（度）。例如填 0、45 或 -45，每次只填一个值。
useFeedforward = false;  % 是否向 controller 传入参考速度（需 controller 支持第 3 个输入参数）

start = [0; 0];          % 车体中心的起始位置（米）
target = [1; 1];         % 参考直线的终点（米）
referenceSpeed = 1;      % 参考点沿直线移动的速度（米/秒）
dt = 0.02;               % 数值积分步长（秒）
maxTime = 30;            % 最大仿真时长（秒）
linearStopSpeed = 1e-3;  % 线速度的静止阈值（米/秒）
angularStopSpeed = 0.06; % 角速度的静止阈值（弧度/秒）

validateattributes(initialHeading, {'numeric'}, {'real', 'finite', 'scalar'}, ...
    'sim_control', 'initialHeading');
validateattributes(useFeedforward, {'logical'}, {'scalar'}, ...
    'sim_control', 'useFeedforward');

% 避免 MATLAB 路径里另一份同名控制器影响仿真结果。
scriptFolder = fileparts(mfilename('fullpath'));
expectedController = fullfile(scriptFolder, 'controller.m');
activeController = which('controller');
if ~strcmp(activeController, expectedController)
    error('sim_control:WrongController', ...
        '请把 MATLAB 当前文件夹切到 %s，并确认同目录的 controller.m 可用。', scriptFolder);
end

if useFeedforward
    ctrlNargin = nargin('controller');
    if ctrlNargin >= 0 && ctrlNargin < 3
        error('sim_control:FeedforwardInputMissing', ...
            ['已开启速度前馈（useFeedforward = true），但 controller.m 当前只接收 %d 个输入参数。' ...
             '请将其签名改为 function [v, w] = controller(state, target, targetVel)。'], ctrlNargin);
    end
end

direction = target - start;
pathLength = norm(direction);
validateattributes(pathLength, {'numeric'}, {'finite', 'positive'}, ...
    'sim_control', '起点到终点的距离');
unitDirection = direction / pathLength;
state = [start; double(initialHeading) * pi / 180];

fig = figure('Name', '差速小车直线跟踪', 'Color', 'w', 'NumberTitle', 'off', ...
    'Position', [80, 100, 1180, 560]);

% 左图：平面轨迹
ax = subplot(2, 2, [1, 3]);
hold(ax, 'on');
grid(ax, 'on');
axis(ax, 'equal');
xlabel(ax, 'x (m)');
ylabel(ax, 'y (m)');
plotTitle = title(ax, sprintf('初始航向 %g°', initialHeading));

points = [start, target];
xlim(ax, [min(points(1, :)) - 0.18, max(points(1, :)) + 0.18]);
ylim(ax, [min(points(2, :)) - 0.18, max(points(2, :)) + 0.18]);
angle = linspace(0, 2*pi, 100);
referenceLine = plot(ax, [start(1), target(1)], [start(2), target(2)], ...
    '--', 'Color', [0.38, 0.42, 0.47], 'LineWidth', 1.2, 'DisplayName', '参考直线');
plot(ax, start(1), start(2), 'ko', 'HandleVisibility', 'off');
plot(ax, target(1), target(2), 'k+', 'HandleVisibility', 'off');

color = [0.10, 0.40, 0.75];
wColor = [0.85, 0.33, 0.10];
trail = animatedline(ax, 'Color', color, 'LineWidth', 1.6, 'DisplayName', '圆心轨迹');
referenceMarker = plot(ax, start(1), start(2), 'o', ...
    'Color', [0.78, 0.25, 0.12], 'MarkerFaceColor', [0.78, 0.25, 0.12], ...
    'MarkerSize', 5, 'DisplayName', '当前参考点');
legend(ax, [referenceLine, trail, referenceMarker], 'Location', 'northwest');
% 圆心表示车体中心，圆内的小箭头表示航向。
body = 0.07 * [cos(angle); sin(angle)];
arrow = [-0.032, 0.040, 0.016, nan, 0.040, 0.016;
          0,     0,     0.015, nan, 0,    -0.015];
car = patch('Parent', ax, 'XData', nan(size(angle)), 'YData', nan(size(angle)), ...
    'FaceColor', [0.88, 0.93, 1], 'EdgeColor', color, 'LineWidth', 1.4, ...
    'HandleVisibility', 'off');
headingArrow = plot(ax, nan, nan, 'Color', color, 'LineWidth', 1.5, 'HandleVisibility', 'off');

% 右上：路径偏差曲线
errAx = subplot(2, 2, 2);
errorLine = animatedline(errAx, 'Color', color, 'LineWidth', 1.6);
grid(errAx, 'on');
xlabel(errAx, '时间 (s)');
ylabel(errAx, '到参考线段的距离 (m)');
title(errAx, '圆心偏离参考路径的误差');
xlim(errAx, [0, 5]);
ylim(errAx, [0, 0.01]);

% 右下：控制量曲线
cmdAx = subplot(2, 2, 4);
grid(cmdAx, 'on');
hold(cmdAx, 'on');
xlabel(cmdAx, '时间 (s)');
title(cmdAx, '底盘控制量曲线');
xlim(cmdAx, [0, 5]);

vAxisLimit = 0.5;
wAxisLimit = 1.0;

yyaxis(cmdAx, 'left');
cmdAx.YColor = color;
vLine = animatedline(cmdAx, 'Color', color, 'LineWidth', 1.6, 'DisplayName', '线速度 v');
ylabel(cmdAx, '线速度 v (m/s)');
ylim(cmdAx, [-vAxisLimit, vAxisLimit]);

yyaxis(cmdAx, 'right');
cmdAx.YColor = wColor;
wLine = animatedline(cmdAx, 'Color', wColor, 'LineWidth', 1.6, 'DisplayName', '角速度 \omega');
ylabel(cmdAx, '角速度 \omega (rad/s)');
ylim(cmdAx, [-wAxisLimit, wAxisLimit]);
legend(cmdAx, [vLine, wLine], 'Location', 'northeast');

peakError = 0;
peakV = 0;
peakW = 0;
step = 0;
anyNonZeroCmd = false;
playbackClock = tic;
while isgraphics(fig)
    time = step * dt;
    pause(max(0, time - toc(playbackClock)));
    if ~isgraphics(fig)
        break;
    end

    progress = min(referenceSpeed * time / pathLength, 1);
    reference = start + direction * progress;
    if progress < 1
        refVel = unitDirection * referenceSpeed;
    else
        refVel = [0; 0];
    end

    position = state(1:2);
    projection = direction.' * (position - start) / pathLength^2;
    nearest = start + direction * min(max(projection, 0), 1);
    pathError = norm(position - nearest);
    peakError = max(peakError, pathError);

    c = cos(state(3));
    s = sin(state(3));
    vertices = body + position;
    arrowPoints = [c, -s; s, c] * arrow + position;
    set(car, 'XData', vertices(1, :), 'YData', vertices(2, :));
    set(headingArrow, 'XData', arrowPoints(1, :), 'YData', arrowPoints(2, :));
    addpoints(trail, position(1), position(2));
    set(referenceMarker, 'XData', reference(1), 'YData', reference(2));
    addpoints(errorLine, time, pathError);

    if useFeedforward
        [v, w] = controller(state, reference, refVel);
    else
        [v, w] = controller(state, reference);
    end
    validateattributes(v, {'numeric'}, {'real', 'finite', 'scalar'}, 'controller', 'v');
    validateattributes(w, {'numeric'}, {'real', 'finite', 'scalar'}, 'controller', 'w');

    v = double(v);
    w = double(w);
    peakV = max(peakV, abs(v));
    peakW = max(peakW, abs(w));

    addpoints(vLine, time, v);
    addpoints(wLine, time, w);
    if time > errAx.XLim(2)
        newXLim = [0, 5 * ceil(time / 5)];
        xlim(errAx, newXLim);
        xlim(cmdAx, newXLim);
    end
    if peakError > errAx.YLim(2)
        ylim(errAx, [0, 1.15 * peakError]);
    end
    if peakV > vAxisLimit
        vAxisLimit = 1.15 * peakV;
        yyaxis(cmdAx, 'left');
        ylim(cmdAx, [-vAxisLimit, vAxisLimit]);
    end
    if peakW > wAxisLimit
        wAxisLimit = 1.15 * peakW;
        yyaxis(cmdAx, 'right');
        ylim(cmdAx, [-wAxisLimit, wAxisLimit]);
    end

    if abs(v) > linearStopSpeed || abs(w) > angularStopSpeed
        anyNonZeroCmd = true;
    end

    % 若连续多步输出均为 0，说明 controller.m 尚未实现或未产生有效控制量。
    if step >= 5 && ~anyNonZeroCmd
        plotTitle.String = sprintf('初始航向 %g°，控制器未启动', initialHeading);
        drawnow;
        error('sim_control:UnimplementedController', ...
            '前 5 步 controller.m 输出的线速度和角速度均接近 0，小车未启动。请先在 controller.m 中实现控制律后再运行。');
    end

    % 等参考点到达终点后，再检查小车是否静止停车。
    if progress >= 1 && abs(v) <= linearStopSpeed && abs(w) <= angularStopSpeed
        plotTitle.String = sprintf('初始航向 %g°，已停车', initialHeading);
        drawnow;
        fprintf('%.2f 秒停车。线速度 %.3g 米/秒，角速度 %.3g 弧度/秒。\n', time, v, w);
        fprintf('圆心距终点 %.3f 米，全程最大路径偏差 %.3f 米。\n', ...
            norm(target - position), peakError);
        fprintf('峰值控制量：|v|_max = %.2f 米/秒，|w|_max = %.2f 弧度/秒。\n', ...
            peakV, peakW);
        break;
    end

    if time >= maxTime
        plotTitle.String = sprintf('初始航向 %g°，已达最大时长', initialHeading);
        drawnow;
        fprintf('已达到最大仿真时长 %.1f 秒，小车未在阈值内停车。\n', maxTime);
        fprintf('圆心距终点 %.3f 米，全程最大路径偏差 %.3f 米。\n', ...
            norm(target - position), peakError);
        break;
    end

    state = state + dt * [v * c; v * s; w];
    if any(~isfinite(state))
        error('sim_control:InvalidState', '仿真位姿超出数值范围，请检查 controller.m 中的速度输出。');
    end
    step = step + 1;
    drawnow limitrate;
end
