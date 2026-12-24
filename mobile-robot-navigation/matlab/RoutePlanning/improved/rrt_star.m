function [path,tree,parent,firstIter,firstPath] = rrt_star(map,budget)
% Uniform samples; steer by at most 30 pixels and rewire in a local ball.
tree = [1 1]; goal = [700 700];
parent = 0; cost = 0;
connects = false; firstIter = nan;
path = zeros(0,2); firstPath = path;
for iter = 1:budget
    sample = [randi(size(map,2)),randi(size(map,1))];
    [d,nearest] = min(vecnorm(tree-sample,2,2));
    if d == 0
        continue
    end
    point = tree(nearest,:) + (sample-tree(nearest,:))*min(1,30/d);
    if ~collisionChecking(tree(nearest,:),point,map)
        continue
    end
    n = size(tree,1)+1;
    lengths = vecnorm(tree-point,2,2);
    radius = min(75,1000*sqrt(log(n)/n));
    near = find(lengths <= radius);
    via = nearest;
    [offers,order] = sort(cost(near)+lengths(near));
    for k = 1:numel(order)
        if offers(k) >= cost(via)+lengths(via)
            break
        end
        candidate = near(order(k));
        if collisionChecking(tree(candidate,:),point,map)
            via = candidate;
            break
        end
    end
    tree(n,:) = point;
    parent(n,1) = via;
    cost(n,1) = cost(via)+lengths(via);
    for v = near'
        newCost = cost(n)+lengths(v);
        if newCost < cost(v)-1e-10 && collisionChecking(point,tree(v,:),map)
            saving = cost(v)-newCost;
            parent(v) = n;
            descendants = v;
            while ~isempty(descendants)
                cost(descendants) = cost(descendants)-saving;
                descendants = find(ismember(parent,descendants));
            end
        end
    end
    connects(n,1) = norm(point-goal)<=50 && collisionChecking(point,goal,map);
    if connects(n) && isnan(firstIter)
        firstIter = iter;
        firstPath = trace(tree,parent,n,goal);
    end
end
reachable = find(connects);
if ~isempty(reachable)
    [~,k] = min(cost(reachable)+vecnorm(tree(reachable,:)-goal,2,2));
    path = trace(tree,parent,reachable(k),goal);
end
end

function p = trace(tree,parent,index,goal)
p = goal;
while index > 0
    if any(tree(index,:) ~= p(end,:))
        p(end+1,:) = tree(index,:);
    end
    index = parent(index);
end
p = flipud(p);
end
