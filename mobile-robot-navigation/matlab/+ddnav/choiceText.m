function label=choiceText(p)
% 显示的是 Theta* 经过通道中点的两段折线路程。优化后的路程另存。
if ~isfield(p,'selected') || p.selected==0
    label='采用单条规划路线';
else
    names='AB'; parts=cell(1,2);
    for k=1:2
        if isfinite(p.distances(k))
            parts{k}=sprintf('%c  %.2f m',names(k),p.distances(k));
        else
            parts{k}=sprintf('%c  不可通行',names(k));
        end
    end
    label=sprintf('%s    /    %s    已选 %c',parts{1},parts{2},names(p.selected));
end
end
