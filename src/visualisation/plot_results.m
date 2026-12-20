function plot_results(data,c,mode)
pal = [0.18 0.20 0.23;0.12 0.43 0.66;0.75 0.33 0.21;0.10 0.52 0.43];
if mode=="montecarlo"
    monte_carlo_figure(data,pal);
else
    trajectory_figure(data,pal);
    tracking_figure(data,pal);
    ekf_figure(data(5),pal);
    thrust_figure(data,pal);
    observer_figure(data(5),c,pal);
    geometry_figure(c,pal);
end
end

function trajectory_figure(logs,p)
fig = canvas([1100 780]);
ax = axes(fig);
hold(ax,'on');
ref = logs(1).reference;
plot3(ax,ref(2,:),ref(1,:),ref(3,:),'--','Color',p(1,:),'DisplayName','Reference');
indices = [1 4 5];
for j = 1:3
    x = logs(indices(j)).truth;
    plot3(ax,x(2,:),x(1,:),x(3,:),'Color',p(j+1,:),'DisplayName',logs(indices(j)).case.label);
end
f = find(logs(5).time>=logs(5).case.faultTime,1);
x = logs(5).truth;
plot3(ax,x(2,f),x(1,f),x(3,f),'o','Color',p(3,:),'MarkerFaceColor',p(3,:), ...
      'MarkerSize',8,'DisplayName','Fault onset at 15 s');
xlabel(ax,'East (m)'); ylabel(ax,'North (m)'); zlabel(ax,'Depth (m)');
title(ax,'40 s helical descent');
set(ax,'ZDir','reverse'); axis(ax,'equal'); grid(ax,'on'); view(ax,42,25);
legend(ax,'Location','eastoutside');
export(fig,'fig1_3d_trajectory');
end

function tracking_figure(logs,p)
fig = canvas([1120 690]);
tl = tiledlayout(fig,2,1,'Padding','loose','TileSpacing','compact');
labels = ["Position error norm (m)","Euler error norm (deg)"];
for j = 1:2
    ax = nexttile(tl); hold(ax,'on');
    ids = [1 4 5];
    for k = 1:3
        log = logs(ids(k));
        y = vecnorm(log.trackingError(3*j-2:3*j,:))*(180/pi)^(j-1);
        plot(ax,log.time,y,'Color',p(k+1,:),'DisplayName',log.case.label);
    end
    [fault,blackout] = events(ax,logs(5));
    ylabel(ax,labels(j));
    if j==1
        fault.HandleVisibility = 'on';
        blackout.HandleVisibility = 'on';
        legend(ax,'Location','northwest','NumColumns',2,'FontSize',8);
    end
end
xlabel(tl,'Time (s)');
title(tl,'Trajectory tracking');
export(fig,'fig2_tracking_error');
end

function ekf_figure(log,p)
fig = canvas([1350 870]);
tl = tiledlayout(fig,3,3,'Padding','loose','TileSpacing','compact');
names = ["North (m)","East (m)","Depth (m)","Roll (deg)","Pitch (deg)","Yaw (deg)"];
for j = 1:6
    ax = nexttile(tl); hold(ax,'on');
    factor = (180/pi)^(j>3);
    plot(ax,log.time,factor*log.estimationError(j,:),'Color',p(2,:),'DisplayName','Estimate minus truth');
    plot(ax,log.time,3*factor*log.sigma(j,:),'--','Color',p(1,:),'DisplayName','±3σ');
    plot(ax,log.time,-3*factor*log.sigma(j,:),'--','Color',p(1,:),'HandleVisibility','off');
    ylabel(ax,names(j)); events(ax,log);
    if j==1, legend(ax,'Location','northwest','FontSize',8); end
end
ax = nexttile(tl,[1 3]); hold(ax,'on');
Pxy = sum(log.sigma(1:2,:).^2,1);
Pz = log.sigma(3,:).^2;
semilogy(ax,log.time,Pxy,'Color',p(2,:),'DisplayName','Horizontal trace');
semilogy(ax,log.time,Pz,'Color',p(4,:),'DisplayName','Depth variance');
set(ax,'YScale','log');
events(ax,log); legend(ax,'Location','northwest','FontSize',8);
ylabel(ax,'Position covariance (m²)');
xlabel(tl,'Time (s)');
title(tl,'Adaptive run EKF error and uncertainty');
export(fig,'fig3_ekf_consistency');
end

function thrust_figure(logs,p)
fig = canvas([1320 950]);
tl = tiledlayout(fig,4,2,'Padding','loose','TileSpacing','compact');
d = logs(4); e = logs(5);
for j = 1:8
    ax = nexttile(tl); hold(ax,'on');
    plot(ax,e.time,d.command(j,:),'--','Color',p(3,:),'DisplayName','Standard command');
    plot(ax,e.time,e.command(j,:),'Color',p(2,:),'DisplayName','Adaptive command');
    plot(ax,e.time,e.produced(j,:),'Color',p(4,:),'DisplayName','Adaptive produced');
    ylabel(ax,sprintf('T%d (N)',j)); events(ax,e);
    if j==1, legend(ax,'Location','northwest','NumColumns',2,'FontSize',8); end
end
xlabel(tl,'Time (s)');
title(tl,'Eight-thruster thrust and load redistribution');
export(fig,'fig4_thruster_redistribution');
fig = canvas([1260 730]);
tl = tiledlayout(fig,2,3,'Padding','loose','TileSpacing','compact');
axesNames = ["Surge (N)","Sway (N)","Heave (N)","Roll (N·m)","Pitch (N·m)","Yaw (N·m)"];
for j = 1:6
    ax = nexttile(tl); hold(ax,'on');
    plot(ax,e.time,e.wrench(j,:),'Color',p(1,:),'DisplayName','Adaptive requested');
    plot(ax,e.time,e.actualWrench(j,:),'Color',p(4,:),'DisplayName','Adaptive achieved');
    plot(ax,d.time,d.wrench(j,:),'--','Color',p(2,:),'DisplayName','Standard requested');
    plot(ax,d.time,d.actualWrench(j,:),'--','Color',p(3,:),'DisplayName','Standard achieved');
    ylabel(ax,axesNames(j));
    events(ax,e);
    if j==1
        key = legend(ax,'NumColumns',4,'FontSize',8);
        key.Layout.Tile = 'south';
    end
end
xlabel(tl,'Time (s)');
title(tl,'Requested and achieved wrench');
export(fig,'fig8_wrench_comparison');
end

function observer_figure(log,c,p)
fig = canvas([1200 930]);
tl = tiledlayout(fig,4,1,'Padding','loose','TileSpacing','compact');
ax = nexttile(tl); hold(ax,'on');
plot(ax,log.time,log.observerResidual(1:3,:)');
label_lines(ax,["Surge","Sway","Heave"]); ylabel(ax,'Force (N)');
events(ax,log); detected(ax,log); legend(ax,'Location','northwest','FontSize',8);
ax = nexttile(tl); hold(ax,'on');
plot(ax,log.time,log.observerResidual(4:6,:)');
label_lines(ax,["Roll","Pitch","Yaw"]); ylabel(ax,'Moment (N·m)');
events(ax,log); detected(ax,log); legend(ax,'Location','northwest','FontSize',8);
ax = nexttile(tl); hold(ax,'on');
stairs(ax,log.time,log.score,'Color',p(2,:),'DisplayName','Best hypothesis score');
yline(ax,c.obs.minScore,'--','Color',p(3,:),'DisplayName','Score threshold');
ylabel(ax,'Scaled score'); events(ax,log); detected(ax,log); legend(ax,'Location','northwest','FontSize',8);
ax = nexttile(tl); hold(ax,'on');
idx = log.case.faultIndex;
stairs(ax,log.time,log.health(idx,:),'Color',p(4,:),'DisplayName','Applied estimate');
stairs(ax,log.time,log.trueHealth(idx,:),'--','Color',p(3,:),'DisplayName','Injected truth');
ylim(ax,[0 1.1]); ylabel(ax,sprintf('T%d effectiveness',idx));
events(ax,log); detected(ax,log); legend(ax,'Location','northwest','FontSize',8);
title(tl,'Inverse-dynamics fault observation');
xlabel(tl,'Time (s)');
export(fig,'fig5_fault_detection');
end

function label_lines(ax,names)
lines = flipud(ax.Children);
for j = 1:numel(names)
    lines(j).DisplayName = names(j);
end
end

function monte_carlo_figure(data,p)
fig = canvas([1250 520]);
tl = tiledlayout(fig,1,2,'Padding','loose','TileSpacing','compact');
metrics = ["PositionRMSE_m","EstPositionRMSE_m"];
labels = ["Tracking RMSE (m)","Position estimation RMSE (m)"];
cases = unique(data.Case,'stable');
for j = 1:2
    ax = nexttile(tl); hold(ax,'on');
    avg = nan(numel(cases),1);
    sd = avg;
    for k = 1:numel(cases)
        values = data.(metrics(j))(data.Case==cases(k) & data.Completed);
        if isempty(values), continue, end
        avg(k) = mean(values);
        sd(k) = std(values);
    end
    b = bar(ax,avg,'FaceColor','flat','EdgeColor','none');
    b.CData = [p(2,:);p(2,:);p(2,:);p(3,:);p(4,:)];
    errorbar(ax,1:numel(cases),avg,sd,'k.','LineWidth',1.1);
    ax.XTick = 1:numel(cases);
    ax.XTickLabel = {'A Nominal','B Actuator','C USBL','D Combined','E Adaptive'};
    ax.XTickLabelRotation = 18;
    ylabel(ax,labels(j)); grid(ax,'on');
end
title(tl,sprintf('Matched evaluation seeds (%d) | mean ± sample SD',numel(unique(data.Seed))));
export(fig,'fig6_benchmark_summary');
end

function geometry_figure(c,p)
fig = canvas([1050 790]);
ax = axes(fig); hold(ax,'on');
[x,y,z] = ellipsoid(0,0,0,0.66,0.24,0.21,40);
surf(ax,x,y,z,'FaceColor',[0.75 0.82 0.87],'FaceAlpha',0.52,'EdgeColor','none', ...
    'DisplayName','Illustrative hull');
r = c.thruster.position; u = c.thruster.direction;
labels = ["Horizontal thrust","Vertical thrust"];
for j = 1:2
    ids = (1:4)+4*(j-1);
    quiver3(ax,r(1,ids),r(2,ids),r(3,ids),0.23*u(1,ids),0.23*u(2,ids),0.23*u(3,ids), ...
        0,'Color',p(j+1,:),'LineWidth',1.8,'MaxHeadSize',0.75,'DisplayName',labels(j));
    scatter3(ax,r(1,ids),r(2,ids),r(3,ids),42,p(j+1,:),'filled','HandleVisibility','off');
    for k = ids
        text(ax,r(1,k),1.19*r(2,k),-0.035,sprintf('T%d',k),'FontSize',11);
    end
end
unit = 0.33*eye(3);
for j = 1:3
    quiver3(ax,0,0,0,unit(1,j),unit(2,j),unit(3,j),0,'Color',p(1,:), ...
        'LineWidth',1.4,'HandleVisibility','off');
end
text(ax,0.36,0,0,'+x'); text(ax,0,0.36,0,'+y'); text(ax,0,0,0.36,'+z');
xlabel(ax,'Forward x (m)'); ylabel(ax,'Starboard y (m)'); zlabel(ax,'Down z (m)');
title(ax,'Body-frame propulsion geometry');
axis(ax,'equal'); grid(ax,'on'); view(ax,38,35); set(ax,'ZDir','reverse');
legend(ax,'Location','eastoutside');
export(fig,'fig7_thruster_geometry');
end

function [fault,shade] = events(ax,log)
xlim(ax,[0 log.time(end)]);
grid(ax,'on');
y = ylim(ax);
a = log.case.dropoutTimes;
shade = patch(ax,a([1 2 2 1]),y([1 1 2 2]),[0.82 0.86 0.91], ...
    'EdgeColor','none','FaceAlpha',0.45,'HandleVisibility','off','DisplayName','USBL blackout');
children = ax.Children;
ax.Children = [children(children~=shade);shade];
ylim(ax,y);
fault = xline(ax,log.case.faultTime,':','Color',[0.58 0.22 0.12], ...
    'HandleVisibility','off','DisplayName','Fault onset');
end

function detected(ax,log)
if log.detection>=0
    xline(ax,log.detection,'--','Color',[0.13 0.47 0.36],'DisplayName','Detected');
end
end

function fig = canvas(sizePixels)
fig = figure('Visible','off','Color','white','Position',[30 30 sizePixels], ...
    'DefaultAxesFontName','DejaVu Sans','DefaultAxesFontSize',10, ...
    'DefaultLineLineWidth',1.3);
end

function export(fig,name)
drawnow;
exportgraphics(fig,fullfile('figures',name+string('.png')),'Resolution',300,'BackgroundColor','white');
close(fig);
end
