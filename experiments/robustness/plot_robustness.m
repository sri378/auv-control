function plot_robustness()
out = fullfile('results','robustness');
folder = fullfile('figures','robustness');
if ~isfolder(folder), mkdir(folder); end
s = readtable(fullfile(out,'summary.csv'),'TextType','string');
d = readtable(fullfile(out,'fault_outcomes.csv'),'TextType','string');
curve(s,d,"PositionPostOnsetRMSE_m",false,'Post-fault position RMSE (m)', ...
    'Faulted tracking by mismatch family',folder,'tracking_degradation');
curve(s,d,"NEES",true,'Mean NEES', ...
    'Faulted navigation consistency by mismatch family',folder,'consistency_degradation');
curve(s,d,"Faults",false,'Correct isolations (of six)', ...
    'Fault isolation by mismatch family',folder,'fault_isolation');
tracePath = fullfile(out,'mechanism_traces.csv');
if isfile(tracePath)
    mechanism(readtable(tracePath,'TextType','string'),folder);
end
end

function mechanism(traces,folder)
f = figure('Visible','off','Color','white','Position',[25 25 1160 800]);
tiles = tiledlayout(f,3,2,'TileSpacing','compact','Padding','loose');
families = ["Actuator","Combined"];
versions = ["V1","StageAGuarded","StageANominalWrench"];
colors = [0.64 0.33 0.20;0.10 0.42 0.61;0.37 0.51 0.33];
metrics = ["TrackingError_m","ForceModelError_N","NEES"];
labels = ["Position error (m)","Force model error (N)","NEES"];
for panel = 1:3
    for family = families
        ax = nexttile(tiles); hold(ax,'on');
        block = traces(traces.Family==family & traces.Condition=="E",:);
        if isempty(block), continue, end
        for j = 1:numel(versions)
            x = block(block.Version==versions(j),:);
            plot(ax,x.Time_s,x.(metrics(panel)),'Color',colors(j,:),'DisplayName',versions(j));
        end
        xline(ax,15,':','HandleVisibility','off');
        if panel==3
            xlabel(ax,'Time (s)'); set(ax,'YScale','log');
        end
        if family=="Actuator", ylabel(ax,labels(panel)); end
        xlim(ax,[0 40]); grid(ax,'on');
        if panel==1
            title(ax,sprintf('%s strong | seed %d',family,block.Seed(1)));
        end
        if panel==1 && family=="Actuator"
            key = legend(ax,{'Corrected V1','Stage A guarded','Stage A, nominal wrench'},'FontSize',9);
            key.Layout.Tile = 'south';
        end
    end
end
title(tiles,'Representative faulted trajectories under strong mismatch');
drawnow;
exportgraphics(f,fullfile(folder,'mechanism_traces.png'),'Resolution',300,'BackgroundColor','white');
close(f);
end

function curve(s,d,metric,logY,yLabel,heading,folder,filename)
families = ["Hydrodynamics","Actuator","Current","Sensors","Combined"];
versions = ["V1","StageAGuarded"];
colors = [0.64 0.33 0.20;0.10 0.42 0.61];
f = figure('Visible','off','Color','white','Position',[25 25 1220 750]);
tiles = tiledlayout(f,2,3,'TileSpacing','compact','Padding','loose');
for j = 1:numel(families)
    ax = nexttile(tiles);
    hold(ax,'on');
    for k = 1:2
        group = metric_group(s,d,metric,families(j),versions(k));
        if metric=="Faults"
            styles = ["--s","-o"];
            markerSize = [8,4];
            plot(ax,group.Severity,group.Correct,styles(k),'Color',colors(k,:), ...
                'DisplayName',versions(k),'MarkerSize',markerSize(k));
        else
            errorbar(ax,group.Severity,group.Mean,group.Mean-group.CI95Low, ...
                group.CI95High-group.Mean,'-o','Color',colors(k,:), ...
                'DisplayName',versions(k),'MarkerFaceColor',colors(k,:));
        end
    end
    if metric=="Faults"
        ylim(ax,[-0.15 6.4]);
        yticks(ax,0:2:6);
    end
    if logY
        set(ax,'YScale','log');
        yline(ax,18,':','HandleVisibility','off');
    end
    xlim(ax,[-0.15 3.15]);
    xticks(ax,0:3); xticklabels(ax,{'Matched','Mild','Moderate','Strong'});
    if j==1 || j==4, ylabel(ax,yLabel); end
    title(ax,families(j)); grid(ax,'on');
    if j==1
        key = legend(ax,{'Corrected V1','Stage A guarded'},'FontSize',9);
        key.Layout.Tile = 'east';
    end
end
title(tiles,heading);
drawnow;
exportgraphics(f,fullfile(folder,[filename,'.png']),'Resolution',300,'BackgroundColor','white');
close(f);
end

function group = metric_group(s,d,metric,family,version)
if metric=="Faults"
    group = d(d.Version==version & d.Condition=="E" & (d.Family=="Matched" | d.Family==family),:);
else
    group = s(s.Version==version & s.Condition=="E" & s.Metric==metric & ...
        (s.Family=="Matched" | s.Family==family),:);
end
group = sortrows(group,'Severity');
end
