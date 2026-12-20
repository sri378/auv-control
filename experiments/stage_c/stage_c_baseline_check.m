function [pairs,differences] = stage_c_baseline_check()
% Compare every overlapping Stage B development run with instrumented A/B.
% Reads only the Stage B development archive and Stage C development results.
% Missing/failed runs and individual differences remain visible in the outputs.
b=readtable(fullfile('results','robustness','runs.csv'),'TextType','string');
profiles=["Healthy","Matched","HealthyActuator","Actuator","Transport"];
conditions=["A","E","A","E","E"];
levels=[0 0 0 0;0 0 0 0;0 3 0 0;0 3 0 0;0 0 0 3];
fields=["PositionRMSE_m","PositionPostOnsetRMSE_m","MaximumDeviation_m", ...
    "AttitudeRMSE_deg","EstPositionRMSE_m","AbsoluteProducedThrust_Ns", ...
    "SquaredProducedThrust_N2s","CommandVariationRMS_Nps","Saturated_pct", ...
    "AboveAllocationResidualThreshold_pct","NormalizedWrenchRMSE"];
% Timing and revised consistency metrics intentionally have different meanings.
pairs=table(); differences=table();
for seed=8501:8506
    for p=1:numel(profiles)
        for arm=["A","B"]
            version="V1"; if arm=="B", version="StageAGuarded"; end
            ix=b.Seed==seed & b.Version==version & b.Condition==conditions(p) & ...
                b.HydroLevel==levels(p,1) & b.ActuatorLevel==levels(p,2) & ...
                b.CurrentLevel==levels(p,3) & b.SensorLevel==levels(p,4);
            assert(sum(ix)==1,'Expected one Stage B row for %d %s %s',seed,profiles(p),arm);
            old=b(ix,:);
            assert(old.FaultInjected==(conditions(p)=="E"),'Fault status mismatch in archive');
            path=fullfile('results','stage_c','development',sprintf('%06d_%s_%s.csv',seed,profiles(p),arm));
            present=isfile(path); newOK=false; mismatch=0; checked=0;
            if present
                n=readtable(path,'TextType','string');
                assert(height(n)==1 && n.Seed==seed && n.Profile==profiles(p) && n.Arm==arm, ...
                    'Unexpected identity in %s',path);
                newOK=logical(n.Completed);
                if old.Completed && newOK
                    for f=fields
                        [differences,changed]=compare(differences,seed,profiles(p),arm,f,old.(f),n.(f));
                        checked=checked+1; mismatch=mismatch+changed;
                    end
                    % Match first-latch diagnostic categories using legacy fault status.
                    oldFlags=[old.FalseAlarm && ~old.FaultInjected, old.FalseAlarm && old.FaultInjected, ...
                        old.FaultInjected && old.FaultIsolated, ...
                        old.FaultInjected && ~old.FalseAlarm && old.WrongIsolation, old.MissedDetection];
                    names=["HealthyAlarm","PreOnsetLatch","CorrectIsolation","WrongIsolation","MissedIsolation"];
                    for k=1:numel(names)
                        [differences,changed]=compare(differences,seed,profiles(p),arm,names(k),double(oldFlags(k)),double(n.(names(k))));
                        checked=checked+1; mismatch=mismatch+changed;
                    end
                    if old.FaultIsolated
                        [differences,changed]=compare(differences,seed,profiles(p),arm,"CorrectDelay_s",old.CorrectIsolationDelay_s,n.CorrectDelay_s);
                        checked=checked+1; mismatch=mismatch+changed;
                    end
                end
            end
            row=table(seed,profiles(p),arm,conditions(p)=="E",logical(old.Completed),present,newOK,checked,mismatch, ...
                'VariableNames',{'Seed','Profile','Arm','FaultInjected','StageBCompleted','StageCPresent','StageCCompleted','ValuesCompared','Differences'});
            pairs=[pairs;row]; %#ok<AGROW>
        end
    end
end
fprintf('Expected pairs: %d; Stage C present: %d; both completed: %d; differing pairs: %d; differing values: %d\n', ...
    height(pairs),sum(pairs.StageCPresent),sum(pairs.StageBCompleted & pairs.StageCCompleted), ...
    sum(pairs.Differences>0),sum(pairs.Differences));
if ~isempty(differences), disp(differences); end
end

function [rows,changed]=compare(rows,seed,profile,arm,metric,a,b)
% CSV archives have roughly 15 significant digits; this detects much smaller
% changes than the scientific effects while allowing decimal roundoff.
tolerance=1e-12+1e-10*max(abs(a),abs(b));
changed=~((isnan(a) && isnan(b)) || (isfinite(a) && isfinite(b) && abs(a-b)<=tolerance) || a==b);
if changed
    row=table(seed,profile,arm,metric,a,b,b-a,tolerance, ...
        'VariableNames',{'Seed','Profile','Arm','Metric','StageB','StageC','Difference','Tolerance'});
    rows=[rows;row];
end
end
