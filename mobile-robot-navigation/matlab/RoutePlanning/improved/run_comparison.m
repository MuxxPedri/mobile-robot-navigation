function run_comparison
% Run from MATLAB. Figures use seed 1; the console also reports seeds 1:10.
root = fileparts(fileparts(mfilename('fullpath')));
out = fullfile(fileparts(fileparts(root)),'outputs','planning');
if ~isfolder(out), mkdir(out); end
previousPath = path; previousRng = rng;
restoreRng = onCleanup(@() rng(previousRng));
restorePath = onCleanup(@() path(previousPath));
addpath(fullfile(root,'A_star'), fullfile(root,'RRT'));
imageMap = rgb2gray(imread(fullfile(root,'RRT','newmap.png')));
astarNames = ["原版 A*","八方向距离 + 同分择优","Theta* 任意角搜索"];
rrtNames = ["均匀采样 RRT","目标偏置 + 路径剪枝","RRT* 邻域重连"];
budget = 1000;
gridLengths = nan(10,3);
firstLengths = nan(10,3);
expanded = zeros(10,3);
attempts = nan(10,3);
lengths = nan(10,3);
for seed = 1:10
    rng(seed,'twister');
    gridMap = obstacle_map(1,1,10,10,10,10);
    reference = A_star_search(gridMap,10,10);
    for mode = 1:3
        if mode == 3
            [p,visits] = theta_search(gridMap,10,10);
        else
            [p,visits] = astar_compare(gridMap,10,10,mode==2);
            assert(abs(routeLength(p)-routeLength(reference)) < 1e-9);
        end
        assert(isempty(p)==isempty(reference));
        if ~isempty(p)
            assert(isequal(p(1,:),gridMap(1,:)) && isequal(p(end,:),gridMap(end,:)));
            blocked = false(10);
            blocked(sub2ind([10,10],gridMap(2:end-1,1),gridMap(2:end-1,2))) = true;
            for j = 2:size(p,1)
                assert(grid_visible(p(j-1,:),p(j,:),blocked));
            end
            gridLengths(seed,mode) = routeLength(p);
        end
        if mode == 1
            assert(isequal(p,reference));
        end
        expanded(seed,mode) = size(visits,1);
        if seed == 1
            if mode == 1
                af = newFigure();
            end
            ax = nexttile(af.Children); hold(ax,'on');
            cells = ones(10);
            cells(sub2ind([10,10],gridMap(2:end-1,2),gridMap(2:end-1,1))) = 0;
            imagesc(ax,1:10,1:10,cells,[0 1]);
            colormap(ax,[0.22 0.25 0.30; 0.97 0.98 0.99]);
            scatter(ax,visits(:,1),visits(:,2),60,[0.46 0.72 0.83],'s','filled');
            plot(ax,p(:,1),p(:,2),'-','Color',[0 0.32 0.70],'LineWidth',2.5);
            endpoints(ax,p);
            axis(ax,'equal'); axis(ax,[0.5 10.5 0.5 10.5]); set(ax,'YDir','normal');
            title(ax,{char(astarNames(mode)),sprintf('出队 %d 个格点  |  路长 %.2f 格',size(visits,1),routeLength(p))});
            xlabel(ax,'浅蓝方块为出队格点，蓝线为最终路径');
        end

        rng(seed,'twister');
        if mode == 3
            [p,tree,parent,iter,raw] = rrt_star(imageMap,budget);
            assert(isempty(p) || routeLength(p)<=routeLength(raw)+1e-8);
        else
            [p,tree,parent,iter,raw] = rrt_compare(imageMap,0.15*(mode==2),budget);
        end
        if ~isempty(p)
            assert(isequal(p(1,:),[1 1]) && isequal(p(end,:),[700 700]));
            for j = 2:size(p,1)
                assert(collisionChecking(p(j-1,:),p(j,:),imageMap));
            end
            firstLengths(seed,mode) = routeLength(raw);
            attempts(seed,mode) = iter;
            lengths(seed,mode) = routeLength(p);
        end
        if seed == 1
            if mode == 1
                rf = newFigure();
            end
            ax = nexttile(rf.Children); hold(ax,'on');
            imagesc(ax,imageMap); colormap(ax,gray);
            from = tree(parent(2:end),:); to = tree(2:end,:);
            gap = nan(1,size(from,1));
            x = [from(:,1)'; to(:,1)'; gap]; y = [from(:,2)'; to(:,2)'; gap];
            plot(ax,x(:),y(:),'Color',[0.65 0.73 0.76]);
            plot(ax,raw(:,1),raw(:,2),'--','Color',[0.87 0.41 0.12],'LineWidth',1.6);
            plot(ax,p(:,1),p(:,2),'-','Color',[0 0.32 0.70],'LineWidth',2.5);
            endpoints(ax,p); axis(ax,'image'); set(ax,'YDir','reverse');
            title(ax,{char(rrtNames(mode)),sprintf('首解 %d 次  |  终值 %.1f 像素  |  %d 个点',iter,routeLength(p),size(p,1))});
            xlabel(ax,'灰线为搜索树，蓝线为最终路径');
            if mode == 2
                xlabel(ax,'橙色虚线为剪枝前路径，蓝线为最终路径');
            elseif mode == 3
                xlabel(ax,sprintf('橙虚线为首解，蓝线为 %d 次采样后的路径',budget));
            end
            fprintf('seed 1, mode %d: it=%d, raw=%.2f, final=%.2f, points=%d\n',...
                mode,iter,routeLength(raw),routeLength(p),size(p,1));
        end
    end
end
exportgraphics(af,fullfile(out,'astar_result.png'),'Resolution',160);
exportgraphics(rf,fullfile(out,'rrt_result.png'),'Resolution',160);
disp('A* dequeued: seed 1 / mean over 10 maps (includes start and goal if reached)');
disp([expanded(1,:);mean(expanded)]);
disp('Grid lengths: seed 1 / mean on solved maps');
disp([gridLengths(1,:);mean(gridLengths,'omitnan')]);
disp('RRT median first path length'); disp(median(firstLengths,'omitnan'));
disp('RRT: successes / median iterations / median length (successful trials)');
disp([sum(isfinite(attempts));median(attempts,'omitnan');median(lengths,'omitnan')]);
end

function f = newFigure()
f = figure('Color','white','Position',[40 80 1450 510]);
if exist('theme','file'), theme(f,'light'); end
set(f,'DefaultAxesFontName','Microsoft YaHei','DefaultTextFontName','Microsoft YaHei');
tiledlayout(f,1,3,'Padding','compact','TileSpacing','compact');
end

function endpoints(ax,p)
plot(ax,p(1,1),p(1,2),'o','MarkerFaceColor',[0.12 0.65 0.40],'Color','k','MarkerSize',8);
plot(ax,p(end,1),p(end,2),'d','MarkerFaceColor',[1 0.55 0.20],'Color','k','MarkerSize',8);
end

function length = routeLength(p)
length = sum(vecnorm(diff(p,1,1),2,2));
end
