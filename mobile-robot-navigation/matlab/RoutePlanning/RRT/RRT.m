%***************************************
%Author: Chaoqun Wang
%Date: 2019-10-15
%***************************************
%% 流程初始化
clearvars; close all;
x_I=1; y_I=1;           % 设置初始点
x_G=700; y_G=700;       % 设置目标点
Thr=50;                 %设置目标点阈值
Delta= 30;              % 设置扩展步长
%% 建树初始化
T.v(1).x = x_I;         % T是我们要做的树，v是节点，这里先把起始点加入到T里面来
T.v(1).y = y_I;
T.v(1).xPrev = x_I;     % 起始节点的父节点仍然是其本身
T.v(1).yPrev = y_I;
T.v(1).dist=0;          %从父节点到该节点的距离，这里可取欧氏距离
T.v(1).indPrev = 0;     %
%% 开始构建树——作业部分
figure(1);
ImpRgb=imread(fullfile(fileparts(mfilename('fullpath')),'newmap.png'));
Imp=rgb2gray(ImpRgb);
imshow(Imp)
xL=size(Imp,1);%地图x轴长度
yL=size(Imp,2);%地图y轴长度
hold on
plot(x_I, y_I, 'ro', 'MarkerSize',10, 'MarkerFaceColor','r');
plot(x_G, y_G, 'go', 'MarkerSize',10, 'MarkerFaceColor','g');% 绘制起点和目标点
count=1;
reachedGoal=false;
for iter = 1:3000
    %Step 1: 在地图中随机采样一个点x_rand
    x_rand = [randi(xL), randi(yL)];

    %Step 2: 遍历树，从树中找到最近邻节点x_near
    [~, parent] = min(([T.v.x] - x_rand(1)).^2 + ([T.v.y] - x_rand(2)).^2);
    x_near = [T.v(parent).x, T.v(parent).y];

    %Step 3: 扩展得到x_new节点
    direction = x_rand - x_near;
    lengthToSample = norm(direction);
    if lengthToSample == 0
        continue
    end
    x_new = x_near + direction * min(1, Delta / lengthToSample);

    %检查节点是否是collision-free
    if ~collisionChecking(x_near,x_new,Imp)
        continue;
    end
    count=count+1;

    %Step 4: 将x_new插入树T
    T.v(count) = struct('x', x_new(1), 'y', x_new(2), ...
        'xPrev', x_near(1), 'yPrev', x_near(2), ...
        'dist', norm(x_new - x_near), 'indPrev', parent);

    %Step 5: 检查是否到达目标点附近
    reachedGoal = norm(x_new - [x_G, y_G]) <= Thr && ...
        collisionChecking(x_new, [x_G, y_G], Imp);

    %Step 6: 将x_near和x_new之间的路径画出来
    plot([x_near(1), x_new(1)], [x_near(2), x_new(2)], 'k-');
    if reachedGoal
        break
    end

   pause(0.1); %暂停0.1s，使得RRT扩展过程容易观察
end
%% 路径已经找到，反向查询
if reachedGoal
    path.pos(1).x = x_G; path.pos(1).y = y_G;
    path.pos(2).x = T.v(end).x; path.pos(2).y = T.v(end).y;
    pathIndex = T.v(end).indPrev; % 终点的父节点
    j=0;
    while 1
        path.pos(j+3).x = T.v(pathIndex).x;
        path.pos(j+3).y = T.v(pathIndex).y;
        pathIndex = T.v(pathIndex).indPrev;
        if pathIndex == 1
            break
        end
        j=j+1;
    end  % 从终点回溯到起点
    path.pos(end+1).x = x_I; path.pos(end).y = y_I; % 加入起点
    for j = 2:length(path.pos)
        plot([path.pos(j).x; path.pos(j-1).x;], [path.pos(j).y; path.pos(j-1).y], 'b', 'Linewidth', 3);
    end
else
    disp('Error, no path found!');
end
