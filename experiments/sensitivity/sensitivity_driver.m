function cleanup = sensitivity_driver()
source = fileread(which('simulate_case'));
source = replace_once(source,'function log = simulate_case(', ...
    'function log = simulate_sensitivity(');
source = replace_once(source,'(inertial && study.arm=="E" && ~scenario.adaptive', ...
    '(inertial && ~scenario.adaptive');
source = replace_once(source,'packet,transport,plantConfig,mismatch,seed,n,study.outages);', ...
    'packet,transport,c,mismatch,seed,n,study.outages);');
source = replace_once(source,'log.shadowCandidate = zeros(1,n+1);', ...
    sprintf('log.shadowCandidate = zeros(1,n+1);\n    log.admission = zeros(5,n+1);'));
source = replace_once(source,'log.bufferBytes(k)=d.bufferBytes;', ...
    sprintf(['log.bufferBytes(k)=d.bufferBytes;\n' ...
    '            log.admission(:,k)=[d.accepted;d.old;d.invalid;d.duplicates;d.replayedSteps];']));
folder = tempname;
mkdir(folder);
file = fopen(fullfile(folder,'simulate_sensitivity.m'),'w');
assert(file>0,'Sensitivity:Driver','Cannot write isolated driver');
fprintf(file,'%s',source);
fclose(file);
addpath(folder);
cleanup = onCleanup(@() dispose(folder));
end

function source = replace_once(source, before, after)
assert(numel(strfind(source,before))==1,'Sensitivity:Driver','Frozen driver layout changed');
source = strrep(source,before,after);
end

function dispose(folder)
rmpath(folder);
clear simulate_sensitivity
delete(fullfile(folder,'simulate_sensitivity.m'));
rmdir(folder);
end
