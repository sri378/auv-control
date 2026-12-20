function row = effort_timing_metrics(log,c)
row = stage_c_metrics(log,c);
basis = null(c.B);
assert(size(basis,2)==2);
normSquared = @(x) sum(x.^2,1);
integral = @(x) trapz(log.time,normSquared(x));
row.CommandNull_N2s = integral(basis'*log.command);
row.ProducedNull_N2s = integral(basis'*log.produced);
row.CommandWrenchBearing_N2s = integral(log.command-basis*(basis'*log.command));
row.ProducedWrenchBearing_N2s = integral(log.produced-basis*(basis'*log.produced));
assert(abs(row.ProducedNull_N2s+row.ProducedWrenchBearing_N2s-row.SquaredProducedThrust_N2s) ...
    <= 1e-9*max(1,row.SquaredProducedThrust_N2s));
post = log.time>=log.case.faultTime;
row.ProducedPostOnset_N2s = trapz(log.time(post),normSquared(log.produced(:,post)));
row.ProducedNullPostOnset_N2s = trapz(log.time(post),normSquared(basis'*log.produced(:,post)));
row.CommandNullPostOnset_N2s = trapz(log.time(post),normSquared(basis'*log.command(:,post)));
row.ProbeRMS_N = sqrt(trapz(log.time,log.probeAmplitude.^2)/log.time(end));
row.ProbeFinal_N = log.probeAmplitude(end);
error = log.wrench-log.actualWrench;
row.AchievedForceErrorRMS_N = sqrt(mean(normSquared(error(1:3,:))));
row.AchievedMomentErrorRMS_Nm = sqrt(mean(normSquared(error(4:6,:))));
row.NominalWrenchErrorRMS = sqrt(mean(normSquared((log.wrench-c.B*log.command)./c.alloc.scale)));
ix = log.imuEpoch & log.time>=c.obs.window;
row.Identifiable_pct = 100*mean(log.identifiable(ix));
row.PostOnsetIdentifiable_pct = 100*mean(log.identifiable(ix & post));
row.MeanMinSingular = mean(log.minSingular(ix));
row.FirstLatch_s = log.detection;
row.LatchIndex = log.faultIndex(end);
end
