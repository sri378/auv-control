function stage_d_shadow_validation()
[c,~,~,~] = stage_c_case("E","Matched");
p = struct('dt',c.dt,'imuStride',c.period.imu,'B',c.B, ...
    'thruster',c.thruster,'obs',c.obs);
n = 701;
clock = (0:(n-1)*p.imuStride)*p.dt;
command = 24*sin(((1:8)'/5+.1)*clock*2*pi);
residual = zeros(6,n);
base = stage_d_shadow_detector(command,residual,p);
assert(all(base.Latched==0 & base.Score==0));
cut = 380;
after = cut*p.imuStride+1;
command(:,after:end) = -2*command(:,after:end);
residual(:,cut+1:end) = 50;
changed = stage_d_shadow_detector(command,residual,p);
keep = base.Time_s<=p.dt*p.imuStride*(cut-1);
assert(isequaln(base(keep,:),changed(keep,:)));
fprintf('PASS | Stage D shadow detector zero residual and causal cutoff.\n');
end
