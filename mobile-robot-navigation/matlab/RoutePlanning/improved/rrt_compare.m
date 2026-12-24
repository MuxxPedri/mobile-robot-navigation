function [path, tree, parent, iter, raw] = rrt_compare(map, goalBias, budget)
if nargin < 3, budget = 3000; end
start = [1, 1];
goal = [700, 700];
tree = start;
parent = 0;
raw = zeros(0,2);
path = raw;
for iter = 1:budget
    if goalBias > 0 && rand < goalBias
        sample = goal;
    else
        sample = [randi(size(map,2)), randi(size(map,1))];
    end
    [~, near] = min(sum((tree - sample).^2, 2));
    delta = sample - tree(near,:);
    d = norm(delta);
    if d == 0
        continue
    end
    point = tree(near,:) + delta * min(1, 30 / d);
    if ~collisionChecking(tree(near,:), point, map)
        continue
    end
    tree(end+1,:) = point;
    parent(end+1,1) = near;
    if norm(point - goal) <= 50 && collisionChecking(point, goal, map)
        index = size(tree,1);
        raw = goal;
        while index > 0
            if any(tree(index,:) ~= raw(end,:))
                raw(end+1,:) = tree(index,:);
            end
            index = parent(index);
        end
        raw = flipud(raw);
        path = raw;
        if goalBias > 0
            path = shortcut(raw, map);
        end
        return
    end
end
end

function path = shortcut(raw, map)
% Keep the farthest visible waypoint, checking in the travel direction.
anchor = 1;
path = raw(anchor,:);
while anchor < size(raw,1)
    next = size(raw,1);
    while next > anchor+1 && ~collisionChecking(raw(anchor,:), raw(next,:), map)
        next = next - 1;
    end
    path(end+1,:) = raw(next,:);
    anchor = next;
end
end
