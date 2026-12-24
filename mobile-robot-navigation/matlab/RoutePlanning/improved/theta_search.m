function [path,visited] = theta_search(map,nx,ny)
% Basic Theta* on cell centres. Corner contact matches the A* baseline.
blocked = false(nx,ny);
blocked(sub2ind([nx,ny],map(2:end-1,1),map(2:end-1,2))) = true;
start = sub2ind([nx,ny],map(1,1),map(1,2));
goal = sub2ind([nx,ny],map(end,1),map(end,2));
[X,Y] = ndgrid(1:nx,1:ny);
h = hypot(X-map(end,1),Y-map(end,2));
g = inf(nx,ny); g(start) = 0;
parent = zeros(nx,ny); parent(start) = start;
open = false(nx,ny); open(start) = true;
closed = false(nx,ny);
visited = zeros(0,2); path = zeros(0,2);
while any(open(:))
    active = find(open);
    [~,best] = min(g(active)+h(active));
    current = active(best);
    open(current) = false;
    closed(current) = true;
    visited(end+1,:) = [X(current),Y(current)];
    if current == goal
        path = visited(end,:);
        while current ~= start
            current = parent(current);
            path(end+1,:) = [X(current),Y(current)];
        end
        path = flipud(path);
        return
    end
    for x = max(1,X(current)-1):min(nx,X(current)+1)
        for y = max(1,Y(current)-1):min(ny,Y(current)+1)
            next = sub2ind([nx,ny],x,y);
            if blocked(next) || closed(next)
                continue
            end
            ancestor = parent(current);
            if grid_visible([X(ancestor),Y(ancestor)],[x,y],blocked)
                via = ancestor;
            else
                via = current;
            end
            cost = g(via) + hypot(x-X(via),y-Y(via));
            if cost < g(next)
                g(next) = cost;
                parent(next) = via;
                open(next) = true;
            end
        end
    end
end
end
