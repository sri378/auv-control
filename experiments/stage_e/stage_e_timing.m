function stage_e_timing()
% Serial microbenchmark of the controller stack, excluding navigation and allocation.
[c,~,~,~,~] = stage_e_case(table("Healthy","Integral",'VariableNames',{'Profile','Arm'}));
dt = c.dt*c.period.control;
selected = readtable(fullfile("results","stage_e","selection.csv"), ...
        "Delimiter",",","VariableNamingRule","preserve");
timeConstant = selected.TimeConstant_s;
count = 5000;
refs = arrayfun(@trajectory_generator, (0:count-1)*dt);
state = [refs.pose];
velocities = [refs.velocity];
rates = [refs.omega];
for k=1:count
    R = ned_kinematics(state(4:6,k));
    state(7:12,k) = [R'*velocities(:,k);rates(:,k)];
end
arms = ["Original","Integral","DOB"];
for arm=arms
    measure(arm,c,dt,refs(1:200),state(:,1:200),timeConstant);
end
time = zeros(count,numel(arms)*3);
for repetition=1:3
    order = 1:numel(arms);
    if mod(repetition,2)==0, order=fliplr(order); end
    for k=order
        time(:,(repetition-1)*numel(arms)+k) = measure(arms(k),c,dt,refs,state,timeConstant);
    end
end
names = repmat(arms,1,3)+"_"+string(repelem(1:3,numel(arms)));
microseconds = 1e6*time;
path = fullfile('results','stage_e');
writetable(array2table(microseconds,'VariableNames',names),fullfile(path,'serial_controller_us.csv'));
ordered = sort(microseconds,1);
summary = table(repmat(arms,1,3)',repelem((1:3)',numel(arms)), ...
    mean(microseconds,1)',ordered(ceil(.95*count),:)',ordered(ceil(.99*count),:)',ordered(end,:)', ...
    'VariableNames',{'Arm','Repetition','Mean_us','P95_us','P99_us','Max_us'});
writetable(summary,fullfile(path,'serial_controller_summary.csv'));
end

function times = measure(arm,c,dt,refs,state,timeConstant)
integral = [];
estimate = [];
times = zeros(numel(refs),1);
for k=1:numel(refs)
    reference = refs(k);
    x = state(:,k);
    nominal = zeros(6,1);
    lastError = zeros(6,1);
    clock = tic;
    [request,velocityError,bias] = fault_tolerant_ctrl(x,reference,c);
    if arm~="Original"
        integral = stage_e_pi(integral,velocityError,c,dt,lastError);
        request = request+integral;
    end
    if arm=="DOB"
        [delta,estimate] = stage_e_dob(estimate,x(7:12),bias,nominal,c.M,c.alloc.scale,dt,timeConstant);
        request = request+delta;
    end
    times(k) = toc(clock);
    assert(all(isfinite(request)));
end
end
