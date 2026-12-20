function plot_stage_a()
out = fullfile('results','stage_a');
folder = fullfile('figures','stage_a');
if ~isfolder(folder), mkdir(folder); end
d = readtable(fullfile(out,'detector_trace.csv'),'TextType','string');
s = readtable(fullfile(out,'sensitivity_windows.csv'),'TextType','string');
m = load(fullfile(out,'trace_logs.mat'),'runs','labels');
palette = [0.12 0.42 0.65;0.72 0.30 0.20;0.06 0.52 0.42;0.47 0.46 0.50];
fig = figure('Visible','off','Color','white','Position',[20 20 1120 860]);
tiles = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','loose');
a = d(d.Run=="V6",:);
b = d(d.Run=="V6TruthState",:);
g = d(d.Run=="StageA",:);
ax = nexttile(tiles); hold(ax,'on');
plot(ax,a.Time_s,a.ScoreT2,'-o','Color',palette(1,:),'MarkerSize',3,'DisplayName','T2 score');
plot(ax,a.Time_s,a.ScoreT3,'-o','Color',palette(2,:),'MarkerSize',3,'DisplayName','T3 score');
plot(ax,b.Time_s,b.ScoreT2,'--','Color',palette(1,:),'DisplayName','T2, truth-state replay');
plot(ax,b.Time_s,b.ScoreT3,'--','Color',palette(2,:),'DisplayName','T3, truth-state replay');
ylabel(ax,'Hypothesis score');
key = legend(ax,'NumColumns',2,'FontSize',9);
key.Location = 'northwest';
marks(ax);
ax = nexttile(tiles); hold(ax,'on');
stairs(ax,a.Time_s,a.QualifiedCandidate,'-','Color',palette(2,:),'DisplayName','V6 qualified');
stairs(ax,g.Time_s,g.QualifiedCandidate,'--','Color',palette(3,:),'DisplayName','Stage A qualified');
stairs(ax,a.Time_s,a.LatchedThruster,':','Color',palette(2,:),'LineWidth',2,'DisplayName','V6 latched');
stairs(ax,g.Time_s,g.LatchedThruster,':','Color',palette(3,:),'LineWidth',2,'DisplayName','Stage A latched');
yticks(ax,0:4); ylim(ax,[-0.1 4.2]);
ylabel(ax,'Thruster index');
legend(ax,'Location','northwest','NumColumns',2,'FontSize',9); marks(ax);
ax = nexttile(tiles); hold(ax,'on');
v6 = m.runs{m.labels=="V6"};
stageA = m.runs{m.labels=="StageA"};
plot(ax,v6.time,v6.health(3,:),'Color',palette(2,:),'DisplayName','V6 T3 estimated');
plot(ax,v6.time,v6.health(2,:),'--','Color',palette(1,:),'DisplayName','V6 T2 estimated');
plot(ax,stageA.time,stageA.health(2,:),'Color',palette(3,:),'DisplayName','Stage A T2 estimated');
yline(ax,0.30,':','Color',palette(4,:),'DisplayName','Injected T2 effectiveness');
ylim(ax,[0.25 1.1]); ylabel(ax,'Effectiveness');
legend(ax,'Location','southwest','NumColumns',2,'FontSize',9); marks(ax);
xlabel(tiles,'Time (s)');
title(tiles,'Seed 177 | transient scores and irreversible latch');
save_figure(fig,folder,'seed177_latch');

fig = figure('Visible','off','Color','white','Position',[20 20 1160 730]);
tiles = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','loose');
healthy = ["Healthy0","Healthy12","Healthy20"];
names = ["0 N","12 N","20 N"];
for j = 1:2
    ax = nexttile(tiles); hold(ax,'on');
    kind = ["Observer regressors","Sensor, nuisance removed"];
    for i = 1:3
        x = s(s.Run==healthy(i) & s.Window=="Nominal" & s.Sensitivity==kind(j),:);
        semilogy(ax,1:8,x{1,"Sigma"+(1:8)},'-o','Color',palette(i,:), ...
            'DisplayName',names(i),'MarkerSize',4);
    end
    set(ax,'YScale','log'); grid(ax,'on');
    xlabel(ax,'Singular value index'); ylabel(ax,'RMS-normalized singular value');
    if j==1, title(ax,'Filtered wrench regressors'); else, title(ax,'Noise-whitened sensor sensitivity'); end
    legend(ax,'Location','northeast');
end
ax = nexttile(tiles); hold(ax,'on');
kind = "Observer regressors";
labels = ["Before loss","First T3 window","V6 latch","T2 recovery","After taper"];
for i = 1:2
    run = ["V6","Fault20"];
    x = s(s.Run==run(i) & s.Sensitivity==kind,:);
    [~,ix] = ismember(labels,x.Window);
    plot(ax,x.End_s(ix),x.SigmaMin(ix),'-o','Color',palette(i,:),'MarkerSize',4);
end
c = config;
yline(ax,c.obs.minSingular,':','Gate 0.23');
ylabel(ax,'Minimum singular value'); xlabel(ax,'Window end (s)');
title(ax,'Observer rank gate through the transient'); grid(ax,'on');
legend(ax,{'Taper after latch','Keep 20 N'},'Location','northeast','FontSize',8);
ax = nexttile(tiles); hold(ax,'on');
for i = 1:2
    run = ["V6","Fault20"];
    x = s(s.Run==run(i) & s.Sensitivity==kind,:);
    [~,ix] = ismember(labels,x.Window);
    plot(ax,x.End_s(ix),x.T2vsFittedT3(ix),'-o','Color',palette(i,:),'MarkerSize',4);
end
ylabel(ax,'Scaled RMS separation'); xlabel(ax,'Window end (s)');
title(ax,'T2 loss vs best bounded T3 fit'); grid(ax,'on');
legend(ax,{'Taper after latch','Keep 20 N'},'Location','northeast','FontSize',8);
title(tiles,'Actuator effectiveness sensitivity from recorded shaft thrust');
save_figure(fig,folder,'sensitivity_and_excitation');
end

function marks(ax)
xlim(ax,[15.4 17]);
grid(ax,'on');
xline(ax,15.9,':','Color',[0.72 0.30 0.20],'HandleVisibility','off');
xline(ax,16.2,':','Color',[0.06 0.52 0.42],'HandleVisibility','off');
end

function save_figure(fig,folder,name)
drawnow;
exportgraphics(fig,fullfile(folder,[name,'.png']),'BackgroundColor','white','Resolution',300);
close(fig);
end
