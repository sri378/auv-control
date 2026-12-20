function animate_trajectory()
% Render actual combined-fault paths from the benchmark, with a fixed view.
source = fullfile('tests','fixtures','benchmark_logs.mat');
assert(isfile(source),'Run run_benchmark to create the trajectory logs first.');
loaded = load(source,'logs');
standard = loaded.logs(4);
adaptive = loaded.logs(5);
fig = figure('Visible','off','Color','white','Position',[30 30 810 615]);
cleanup = onCleanup(@() close(fig)); %#ok<NASGU>
ax = axes(fig);
hold(ax,'on');
ref = adaptive.reference;
plot3(ax,ref(2,:),ref(1,:),ref(3,:),'--','Color',[0.25 0.27 0.30], ...
    'DisplayName','Reference');
colors = [0.75 0.33 0.21;0.10 0.52 0.43];
names = ["Combined standard","Combined adaptive"];
for j = 1:2
    trail(j) = plot3(ax,NaN,NaN,NaN,'Color',colors(j,:),'LineWidth',2, ...
        'DisplayName',names(j)); %#ok<AGROW>
    marker(j) = plot3(ax,NaN,NaN,NaN,'o','Color',colors(j,:), ...
        'MarkerFaceColor',colors(j,:),'HandleVisibility','off'); %#ok<AGROW>
end
xlabel(ax,'East (m)'); ylabel(ax,'North (m)'); zlabel(ax,'Depth (m)');
set(ax,'ZDir','reverse');
allPositions = [ref(1:3,:),standard.truth(1:3,:),adaptive.truth(1:3,:)];
extent = [min(allPositions,[],2)-0.15,max(allPositions,[],2)+0.15];
axis(ax,'equal');
xlim(ax,extent(2,:)); ylim(ax,extent(1,:)); zlim(ax,extent(3,:));
grid(ax,'on'); view(ax,42,25);
legend(ax,'Location','northeast');
destination = fullfile('figures','trajectory_animation.gif');
paths = {standard.truth,adaptive.truth};
frames = 1:100:numel(adaptive.time);
for k = 1:numel(frames)
    j = frames(k);
    for i = 1:2
        p = paths{i};
        set(trail(i),'XData',p(2,1:j),'YData',p(1,1:j),'ZData',p(3,1:j));
        set(marker(i),'XData',p(2,j),'YData',p(1,j),'ZData',p(3,j));
    end
    status = "Thrusters healthy";
    if adaptive.time(j) >= adaptive.case.faultTime
        status = "Thruster "+adaptive.case.faultIndex+" degraded";
    end
    if adaptive.drop(j)
        status = status + " | USBL blackout";
    end
    title(ax,sprintf('Helical descent | %04.1f s | %s',adaptive.time(j),status));
    drawnow;
    rgb = print(fig,'-RGBImage','-r96');
    [indexed,palette] = rgb2ind(rgb,128,'nodither');
    if k==1
        imwrite(indexed,palette,destination,'gif','LoopCount',inf,'DelayTime',0.2);
    else
        imwrite(indexed,palette,destination,'gif','WriteMode','append','DelayTime',0.2);
    end
end
info = imfinfo(destination);
assert(numel(info)==numel(frames) && all([info.Width]==info(1).Width) ...
    && all([info.Height]==info(1).Height),'Animation frame size or count mismatch.');
fprintf('Wrote %s (%d frames).\n',destination,numel(frames));
end
