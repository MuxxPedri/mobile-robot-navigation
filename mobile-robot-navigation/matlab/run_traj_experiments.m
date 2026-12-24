function run_traj_experiments
% 离线实验。进入“matlab”后执行 run_traj_experiments。
% 运行课程示例，做单因素试验，再复现并优化原版 RRT 路径。无需 ROS。
here = fileparts(mfilename('fullpath'));
out = fullfile(fileparts(here),'outputs','trajectory');
if ~isfolder(out), mkdir(out); end
oldPath = path; oldRng = rng; visible = get(groot,'defaultFigureVisible');
restore = onCleanup(@() restoreSettings(oldPath,oldRng,visible)); %#ok<NASGU>
set(groot,'defaultFigureVisible','off');
addpath(fullfile(here,'RoutePlanning','RRT'),fullfile(here,'RoutePlanning','improved'));

% 在独立工作区运行原脚本，其 clearvars 不影响本函数。
[ref,base,box,refine,lambda0,dt0] = runCourseExample();
assert(refine==4 && lambda0==.002 && dt0==.02);
assert(max(abs(smoothPath(ref,lambda0,dt0/refine)-base),[],'all') < 1e-9);
checkFile = fullfile(out,'course_reference.mat');
if isfile(checkFile)
    check = load(checkFile);
    assert(isequal(ref,check.Xref) && max(abs(base-check.Xopt),[],'all') < 1e-9);
end
% 固定 dt 改变 lambda，固定 lambda 改变 dt。两组均保留默认参数。
lambdaList = [0 .0005 .001 .002 .004 .008]';
dtList = [.08 .04 .02 .015 .01]';
[L,pathsL] = sweep(ref,lambdaList,dt0*ones(size(lambdaList)),refine,box);
[D,pathsD] = sweep(ref,lambda0*ones(size(dtList)),dtList,refine,box);
assert(~L.Collision(4) && L.Collision(5) && L.Collision(6));
assert(max(abs(pathsL{end}-pathsD{end}),[],'all') < 1e-9);
disp(L); disp(D);
writetable(L,fullfile(out,'lambda_sweep.csv'));
writetable(D,fullfile(out,'dt_sweep.csv'));

% 路径来自上次三算法对比的第一组，关闭目标偏置和剪枝。
map = rgb2gray(imread(fullfile(here,'RoutePlanning','RRT','newmap.png')));
boxes = mapRectangles(map);
rng(1,'twister');
[raw,~,~,iterations] = rrt_compare(map,0,3000);
assert(iterations==141 && size(raw,1)==42 && abs(pathLength(raw)-1232.916627)<1e-5);
checkFile = fullfile(out,'rrt_reference.mat');
if isfile(checkFile)
    check = load(checkFile);
    assert(isequal(size(raw),size(check.rawRRT)) && max(abs(raw-check.rawRRT),[],'all')<1e-9);
end
% 保留原始节点，每段按约 5 像素等分。加密不改变原折线的几何形状。
rrtRef = raw(1,:);
for j = 1:size(raw,1)-1
    v = raw(j+1,:) - raw(j,:);
    count = max(1,round(norm(v)/5));
    rrtRef = [rrtRef; raw(j,:) + ((1:count)'/count)*v]; %#ok<AGROW>
end
assert(abs(pathLength(rrtRef)-pathLength(raw)) < 1e-8);
assert(abs(maxTurn(rrtRef)-maxTurn(raw)) < 1e-8);
% 从过强的平滑开始，每次将权重减半，检查整段及原地图碰撞函数。
% 8 像素只用于本图对照，未标定为实车净空。
marginPx = 8;
weights = [0; .016 * 2.^(-(0:5))'];
[R,candidates] = sweep(rrtRef,weights,dt0*ones(size(weights)),refine,boxes);
R.GridFree = false(height(R),1);
for j = 1:height(R)
    R.GridFree(j) = gridFree(candidates{j},map);
end
chosen = find(R.Lambda>0 & ~R.Collision & R.GridFree & R.MinGap>=marginPx,1);
assert(~isempty(chosen),'No feasible smoothed path. Replan or change the candidate set.');
rrtOpt = candidates{chosen};
assert(gridFree(raw,map) && R.GridFree(1) && R.MinGap(1)>0);
assert(isequal(rrtOpt([1 end],:),raw([1 end],:)));
R.Selected = (1:height(R))'==chosen;
disp(R);
writetable(R,fullfile(out,'rrt_sweep.csv'));
writematrix(raw,fullfile(out,'rrt_original_xy.csv'));
writematrix([rrtRef rrtOpt],fullfile(out,'rrt_reference_optimized_xy.csv'));
save(fullfile(out,'trajectories.mat'),'ref','base','box','refine','L','D','pathsL','pathsD',...
    'raw','iterations','rrtRef','rrtOpt','boxes','marginPx','R','chosen','candidates');
fprintf('Verified original RRT: %d iterations, %d vertices, %d samples.\n',iterations,size(raw,1),size(rrtRef,1));
fprintf('Selected lambda=%g, length %.5f -> %.5f (%.4f%% shorter), turn %.5f -> %.5f, gap %.5f -> %.5f.\n',...
    R.Lambda(chosen),R.Length(1),R.Length(chosen),100*(1-R.Length(chosen)/R.Length(1)),...
    R.MaxTurn_deg(1),R.MaxTurn_deg(chosen),R.MinGap(1),R.MinGap(chosen));
plot_traj_results(out);
end

function restoreSettings(oldPath,oldRng,visible)
path(oldPath); rng(oldRng); set(groot,'defaultFigureVisible',visible);
end

function [ref,opt,box,refine,weight,step] = runCourseExample()
% 提前声明脚本中的同名变量，避免 MATLAB 把 lower、upper 解析为字符串函数。
lower = []; upper = []; %#ok<NASGU>
sim_traj_opt;
ref = Xref; opt = Xopt; box = [lower upper]; refine = sampleRefinement;
weight = lambda; step = dt;
assert(clearPath == (minGap(opt,box)>0));
close(fig);
end

function [T,paths] = sweep(ref,lambda,dt,refine,boxes)
% 坐标单位与输入一致。每行的速度项降幅均相对于本行时间步下的原路径。
m = numel(lambda); paths = cell(m,1); data = zeros(m,8);
for i = 1:m
    h = dt(i)/refine;
    p = smoothPath(ref,lambda(i),h);
    assert(isequal(p([1 end],:),ref([1 end],:)) && all(isfinite(p),'all'));
    paths{i} = p;
    v0 = sum((diff(ref)/h).^2,'all'); v1 = sum((diff(p)/h).^2,'all');
    data(i,:) = [lambda(i)/h^2, pathLength(p), maxTurn(p), max(vecnorm(p-ref,2,2)),...
        minGap(p,boxes),v0,v1,100*(1-v1/v0)];
end
T = array2table([lambda dt data],'VariableNames',{'Lambda','dt_s','a','Length',...
    'MaxTurn_deg','MaxDeviation','MinGap','SpeedCostRef','SpeedCostOpt','Reduction_pct'});
T.Collision = T.MinGap==0;
end

function p = smoothPath(ref,lambda,h)
% 与 sim_traj_opt.m 相同的固定端点二次优化，同时解出 x、y 坐标。
n = size(ref,1)-2; e = ones(n,1); a = lambda/h^2;
A = spdiags([-a*e (1+2*a)*e -a*e],-1:1,n,n);
b = ref(2:end-1,:);
b(1,:) = b(1,:)+a*ref(1,:);
b(end,:) = b(end,:)+a*ref(end,:);
p = [ref(1,:); A\b; ref(end,:)];
end

function s = pathLength(p)
s = sum(vecnorm(diff(p),2,2));
end

function angle = maxTurn(p)
v = diff(p); v = v(vecnorm(v,2,2)>1e-12,:);
angle = max(abs(rad2deg(diff(unwrap(atan2(v(:,2),v(:,1)))))));
end

function boxes = mapRectangles(map)
% 由 newmap.png 提取左右分开的实心矩形，黑像素边界在像素中心的 ±0.5 处。
mask = map~=255; occupied = any(mask,1);
edges = diff([false occupied false]);
left = find(edges==1); right = find(edges==-1)-1;
boxes = zeros(numel(left),4); reconstructed = false(size(mask));
for i = 1:numel(left)
    cols = left(i):right(i);
    rows = find(any(mask(:,cols),2));
    reconstructed(rows(1):rows(end),cols) = true;
    boxes(i,:) = [left(i)-.5 rows(1)-.5 right(i)+.5 rows(end)+.5];
end
assert(isequal(mask,reconstructed),'This experiment assumes disjoint solid rectangular obstacles.');
end

function ok = gridFree(p,map)
ok = true;
for k = 1:size(p,1)-1
    if ~collisionChecking(p(k,:),p(k+1,:),map)
        ok = false; return
    end
end
end

function gap = minGap(p,boxes)
% 闭矩形与所有线段做参数区间求交。若不相交，最近点必涉及线段端点
% 或矩形顶点，故再计算端点到矩形、四个顶点到各线段的精确最小距离。
gap = inf; start = p(1:end-1,:); d = diff(p); d2 = sum(d.^2,2);
for j = 1:size(boxes,1)
    lo = boxes(j,1:2); hi = boxes(j,3:4);
    t0 = zeros(size(d,1),1); t1 = ones(size(t0));
    for dim = 1:2
        x = start(:,dim); moving = d(:,dim)~=0;
        t0(~moving & (x<lo(dim) | x>hi(dim))) = inf;
        s = (lo(dim)-x(moving))./d(moving,dim);
        t = (hi(dim)-x(moving))./d(moving,dim);
        t0(moving) = max(t0(moving),min(s,t));
        t1(moving) = min(t1(moving),max(s,t));
    end
    if any(t0<=t1), gap = 0; return; end
    gap = min(gap,min(vecnorm(max(0,max(lo-p,p-hi)),2,2)));
    corners = [lo;hi;lo(1) hi(2);hi(1) lo(2)];
    for i = 1:4
        w = corners(i,:) - start;
        t = sum(w.*d,2)./max(d2,realmin);
        gap = min(gap,min(vecnorm(w-min(1,max(0,t)).*d,2,2)));
    end
end
end
