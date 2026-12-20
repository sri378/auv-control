function assert_complete_log(log)
fields = fieldnames(log);
for j = 1:numel(fields)
    values = log.(fields{j});
    if isnumeric(values)
        assert(all(isfinite(values),'all'),'AUV:Nonfinite','Nonfinite field %s.',fields{j});
    end
end
assert(max(vecnorm(log.trackingError(1:3,:))) < 10 && ...
       max(abs(log.truth(5,:))) < 1.2 && max(abs(log.estimate(5,:))) < 1.2, ...
       'AUV:Unstable','Run exceeded the tracking or Euler-angle stability guard.');
end
