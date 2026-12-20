function [c,scenario,plant,m] = robustness_case(spec)
if spec.Version=="StageANominalWrench"
    c = performance_config("StageAGuarded");
    c.ekf.faultAware = false;
else
    c = performance_config(spec.Version);
end
[scenario,plant] = performance_case(c,spec.Condition);
scenario.adaptive = spec.Adaptive;
m = mismatch_spec([spec.HydroLevel,spec.ActuatorLevel,spec.CurrentLevel,spec.SensorLevel]);
end
