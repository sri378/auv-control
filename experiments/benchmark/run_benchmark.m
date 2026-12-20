function run_benchmark()
% Stage 6a. Run the five matched demonstration scenarios.
c = config;
cases = scenarios;
if ~isfolder('results'), mkdir('results'); end
if ~isfolder('figures'), mkdir('figures'); end
diary(fullfile('results','benchmark_execution.log'));
finish = onCleanup(@() diary('off')); %#ok<NASGU>
fprintf('\nStage 6a | Benchmark, MATLAB %s, seed %d\n',version,c.benchmarkSeed);
for j = 1:numel(cases)
    logs(j) = simulate_case(c,cases(j),c.benchmarkSeed); %#ok<AGROW>
    assert_complete_log(logs(j));
    rows(j) = benchmark_metrics(logs(j),c); %#ok<AGROW>
    fprintf('%s %-18s tracking %.4f m | post %.4f m | estimated %.4f m | detection %.2f s\n', ...
        rows(j).Case,cases(j).label,rows(j).PositionRMSE_m,rows(j).PositionPostOnsetRMSE_m, ...
        rows(j).EstPositionRMSE_m,rows(j).DetectionDelay_s);
end
writetable(struct2table(rows),fullfile('results','benchmark_metrics.csv'));
save(fullfile('results','benchmark_logs.mat'),'logs','c','-v7');
writetable(geometry_metrics(c),fullfile('results','geometry_metrics.csv'));
plot_results(logs,c,"benchmark");
end
