function stage_e_validation()
% Validate unchanged controller output and the bounded integral in isolation.
[c,s,plant,m] = stage_c_case("E","Transport");
c.duration = .8;
base = stage_e_stage_d_simulate(c,s,8501,plant,false,m);
actual = simulate_case(c,s,8501,plant,false,m);
fields = {'runtime','estimatorTime','replayTime'};
assert(isequaln(rmfield(base,fields),rmfield(actual,fields)));
fprintf('PASS | Stage D default closed-loop histories reproduced exactly.\n');

params = struct('M',diag(1:6),'velocityGain',2*ones(6,1), ...
    'alloc',struct('scale',ones(6,1)));
e = [1;0;0;0;0;0];
x = stage_e_pi([],e,params,.02,zeros(6,1));
assert(isequal(x,.02*e));
for k=1:200
    x = stage_e_pi(x,e,params,.02,zeros(6,1));
end
assert(abs(norm(x)-.6)<1e-12);
u = stage_e_pi(x,zeros(6,1),params,.02,e/10);
assert(abs(u(1)-.592)<1e-12 && all(u(2:6)==0));
fprintf('PASS | integral sign, confinement and allocation unwind.\n');

for timeConstant = [.35,2/3]
    memory = [];
    for k=0:20
        [correction,memory] = stage_e_dob(memory,.02*k*.2*e,zeros(6,1),.1*e, ...
            eye(6),ones(6,1),.02,timeConstant);
        expected = -.1*(1-exp(-.02*k/timeConstant))*e;
        assert(norm(correction-expected)<1e-12);
    end
end
[c,s,plant,m,x] = stage_e_case(table("Combined","DOB",'VariableNames',{'Profile','Arm'}));
c.duration = .8;
log = simulate_case(c,s,750201,plant,false,m,x);
assert(all(isfinite(log.estimate),'all') && all(log.navigationHealth==1,'all'));
assert(max(vecnorm(log.compensationWrench./c.alloc.scale))<=.6+1e-12);
fprintf('PASS | observer constant wrench sign, discrete pole, shadow-mode and bounded output.\n');
end
