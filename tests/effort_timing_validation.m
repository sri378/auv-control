function effort_timing_validation()
% The archived MATLAB source is provided under a temporary function name.
test_replay_modes();
test_harness();
fprintf('PASS | effort and timing equivalence, boundary and causal taper tests.\n');
end

function test_replay_modes()
[c,~,~,~] = stage_c_case("E","Matched");
p = stage_c_nav_params(c,zeros(18,1));
for horizon = [0,.03,.70]
    reference = stage_c_replay_frozen('init',p,'replay',horizon);
    variants = {'frozen','lean','profile'};
    candidates = repmat({stage_c_replay('init',p,'replay',horizon)},size(variants));
    for epoch = 0:85
        tick = epoch*p.period.imu;
        packet = struct('tick',tick,'time',tick*p.dt,'imu',[.01;0;-p.gravity;0;.01;.02]);
        events = [];
        if mod(epoch,6)==0 && epoch>=6
            for age = [0,3,4]
                a = (epoch-age)*p.period.imu;
                e = struct('sensor','depth','value',.02*epoch,'R',.002, ...
                    'id',uint64(1+a),'acquisitionTick',a,'acquisitionTime',a*p.dt, ...
                    'arrivalTick',tick,'arrivalTime',tick*p.dt);
                events = [events,e,e]; %#ok<AGROW> Duplicate packets are intentional.
            end
        end
        [reference,s,diag] = stage_c_replay_frozen('step',reference,packet,events,p);
        for j = 1:numel(variants)
            option = variants{j};
            [candidates{j},t,check] = stage_c_replay('step',candidates{j},packet,events,p,option);
            assert(isequaln(reference,candidates{j}) && isequaln(s,t));
            if strcmp(option,'profile')
                assert(numel(check.sections)==7 && all(isfinite(check.sections)));
                check = rmfield(check,'sections');
            end
            if strcmp(option,'lean')
                assert(check.bufferBytes==0);
            else
                assert(check.bufferBytes==diag.bufferBytes);
            end
            excluded = {'replaySeconds','bufferBytes'};
            assert(isequaln(rmfield(diag,excluded),rmfield(check,excluded)));
        end
    end
end
fprintf('PASS | default, lean and profiled modes match frozen state, ring and event diagnostics at three history bounds.\n');
end

function test_harness()
for arm = ["A","B","C","D","E"]
    [c,s,plant,m] = stage_c_case(arm,"Transport");
    c.duration = 2;
    reference = simulate_case_frozen(c,s,8501,plant,false,m);
    current = simulate_case(c,s,8501,plant,false,m);
    exclude = {'runtime','estimatorTime','replayTime'};
    assert(isequaln(rmfield(reference,exclude),rmfield(current,exclude)));
end
fprintf('PASS | all five default harness arms reproduce the archived non-timing histories.\n');
[c,s,plant,m] = stage_c_case("E","Matched");
c.duration = 19;
reference = simulate_case(c,s,8501,plant,false,m);
tapered = simulate_case(c,s,8501,plant,false,m,struct('taperProbe',true));
assert(reference.detection>=0 && tapered.detection==reference.detection);
pre = reference.time < reference.detection;
assert(isequal(reference.command(:,pre),tapered.command(:,pre)));
assert(all(tapered.probeAmplitude(pre)==20) && tapered.probeAmplitude(end)<20);
assert(all(tapered.navigationHealth==1,'all'));
fprintf('PASS | taper starts at the causal first latch with identical preceding commands.\n');
end
