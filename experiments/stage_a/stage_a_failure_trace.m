function stage_a_failure_trace()
% Inspect all stubborn Stage A development failures without retuning them.
out = fullfile('results','stage_a');
r = readtable(fullfile(out,'development_runs.csv'),'TextType','string');
r = r(r.Version=="StageA" & r.WrongIsolation==1,:);
result = cell(height(r),1);
for j = 1:height(r)
    c = performance_config("StageA");
    c.obs.trace = true;
    [scenario,p] = performance_case(c,r.Condition(j));
    scenario.adaptive = true;
    log = simulate_case(c,scenario,r.Seed(j),p);
    assert(log.faultIndex(end)==r.DetectedThruster(j));
    d = log.observerDecisions;
    d = d(d(:,1)>=log.detection-0.31 & d(:,1)<=log.detection+0.2,:);
    m = size(d,1);
    result{j} = table(repmat(r.Seed(j),m,1),repmat(r.Condition(j),m,1), ...
        repmat(r.InjectedThruster(j),m,1),d(:,1),d(:,2),d(:,3),d(:,4),d(:,5), ...
        d(:,6),d(:,7),d(:,7)./max(d(:,6),eps),d(:,8),d(:,17+r.InjectedThruster(j)), ...
        d(sub2ind(size(d),(1:m)',17+d(:,2))), ...
        'VariableNames',{'Seed','Condition','TrueThruster','Time_s','Winner','QualifiedCandidate', ...
        'Streak','Latched','Score','Gap','RelativeGap','SigmaMin','TrueLossFit','WinnerLossFit'});
end
if ~isempty(result)
    writetable(vertcat(result{:}),fullfile(out,'persistent_failures.csv'));
end
end
