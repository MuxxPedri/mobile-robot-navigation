function visible = grid_visible(a,b,blocked)
% Check each cell interior traversed by the segment. Corner contact is allowed.
span = abs(b-a);
cuts = [0 1];
for axis = 1:2
    if span(axis) > 0
        cuts = [cuts, (0.5:1:span(axis)-0.5)/span(axis)];
    end
end
cuts = unique(cuts);
midpoints = (cuts(1:end-1)+cuts(2:end))'/2;
cells = round(a + midpoints.*(b-a));
visible = ~any(blocked(sub2ind(size(blocked),cells(:,1),cells(:,2))));
end
