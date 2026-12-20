function plot_performance(rows,pairs,out)
folder = fullfile('figures','performance');
if ~isfolder(folder), mkdir(folder); end
p = [0.69 0.31 0.21;0.09 0.42 0.62;0.10 0.52 0.43];
f = figure('Visible','off','Position',[50 50 1100 490],'Color','white');
tl = tiledlayout(f,1,2,'Padding','loose','TileSpacing','compact');
ax = nexttile(tl);
hold(ax,'on');
pair = pairs(pairs.Comparison=="Between versions" & pairs.Condition=="E" & pairs.Valid,:);
for k = 1:height(pair)
    plot(ax,[1 2],[pair.ReferenceRMSE_m(k),pair.CandidateRMSE_m(k)],'-o','Color',[0.65 0.71 0.76], ...
        'MarkerSize',3,'HandleVisibility','off');
end
plot(ax,[1 2],[mean(pair.ReferenceRMSE_m),mean(pair.CandidateRMSE_m)],'-o','Color',p(2,:), ...
    'LineWidth',2.7,'MarkerFaceColor',p(2,:),'DisplayName','Mean');
xlim(ax,[0.7 2.3]); xticks(ax,1:2); xticklabels(ax,{'Audited adaptive','Optimised adaptive'});
ylabel(ax,'Post-fault position RMSE (m)');
title(ax,'Matched tracking across 30 seeds'); grid(ax,'on');
legend(ax,'Location','northwest');
ax = nexttile(tl); hold(ax,'on');
for j = 1:2
    version = ["V0","V6"];
    x = rows(rows.Version==version(j) & rows.Condition=="E" & rows.Completed==1,:);
    scatter(ax,x.SquaredProducedThrust_N2s/1000,x.PositionPostOnsetRMSE_m,25,p(2*j-1,:),'filled');
end
xlabel(ax,'Squared produced thrust (10³ N²·s)'); ylabel(ax,'Post-fault position RMSE (m)');
title(ax,'Tracking and actuator effort'); grid(ax,'on');
legend(ax,{'Audited adaptive','Optimised adaptive'},'Location','northwest');
save_figure(f,folder,'tracking_and_effort');
demonstration(folder,out,p);

path = fullfile(out,'ablation_runs.csv');
if ~isfile(path), return, end
a = readtable(path,'TextType','string');
f = figure('Visible','off','Position',[50 50 1120 730],'Color','white');
tl = tiledlayout(f,2,2,'Padding','loose','TileSpacing','compact');
versions = "V"+(0:6);
metrics = ["PositionPostOnsetRMSE_m","NEES","SquaredProducedThrust_N2s","CommandSignChanges2N"];
names = ["Post-fault position RMSE (m)","Mean NEES","Squared produced thrust (N²·s)","Command reversals"];
for k = 1:4
    ax = nexttile(tl); hold(ax,'on');
    values = zeros(2,7);
    for j = 1:7
        d = a(a.Version==versions(j) & a.Condition=="D" & a.Completed==1,:);
        e = a(a.Version==versions(j) & a.Condition=="E" & a.Completed==1,:);
        values(:,j) = [mean(d.(metrics(k)));mean(e.(metrics(k)))];
    end
    plot(ax,0:6,values(1,:),'-o','Color',p(1,:),'DisplayName','Standard allocation');
    plot(ax,0:6,values(2,:),'-o','Color',p(3,:),'DisplayName','Adaptive allocation');
    if k==2
        yline(ax,18,':','Reference 18','HandleVisibility','off');
        set(ax,'YScale','log');
    end
    xticks(ax,0:6); xticklabels(ax,versions); ylabel(ax,names(k)); grid(ax,'on');
    if k==1, legend(ax,'Location','northeast'); end
end
title(tl,'Staged development ablation | matched-seed means');
save_figure(f,folder,'ablation');
end

function demonstration(folder,out,p)
path = fullfile(out,'demonstration_logs.mat');
if ~isfile(path), return, end
data = load(path,'logs','jobs');
j = data.jobs;
selected = {j.Version=="V0" & j.Condition=="D" & ~j.Oracle, ...
    j.Version=="V0" & j.Condition=="E",j.Version=="V6" & j.Condition=="E",j.Oracle};
names = ["Audited standard","Audited adaptive","Optimised adaptive","Oracle offline"];
colors = [p;0.27 0.28 0.32];
f = figure('Visible','off','Position',[50 50 1070 740],'Color','white');
tl = tiledlayout(f,3,1,'Padding','loose','TileSpacing','compact');
for panel = 1:3
    ax = nexttile(tl); hold(ax,'on');
    for k = 1:numel(selected)
        run = data.logs{selected{k}};
        if isempty(run), continue, end
        t = run.time;
        switch panel
            case 1
                y = vecnorm(run.trackingError(1:3,:));
            case 2
                t = t(run.sensor(1,:));
                y = max(movmedian(run.nees(run.sensor(1,:)),51),0.1);
            otherwise
                if k==4, continue, end
                y = run.health(2,:);
        end
        plot(ax,t,y,'Color',colors(k,:),'DisplayName',names(k),'LineWidth',1.25);
    end
    xline(ax,15,':','HandleVisibility','off');
    xlim(ax,[0 40]); grid(ax,'on');
    if panel==2
        set(ax,'YScale','log');
        yline(ax,18,':','HandleVisibility','off');
    elseif panel==3
        yline(ax,0.30,'--','Injected effectiveness','HandleVisibility','off');
        ylim(ax,[0 1.08]);
    end
    units = ["Position error (m)","NEES | 0.51 s median","T2 remaining effectiveness"];
    ylabel(ax,units(panel));
    if panel==1
        legend(ax,'Location','northwest','NumColumns',2,'FontSize',8);
    end
end
xlabel(tl,'Time (s)');
title(tl,'Demonstration | Thruster 2 loses 70% at 15 s');
save_figure(f,folder,'fault_aware_demonstration');
end

function save_figure(f,folder,name)
drawnow;
exportgraphics(f,fullfile(folder,[name,'.png']),'Resolution',300,'BackgroundColor','white');
close(f);
end
