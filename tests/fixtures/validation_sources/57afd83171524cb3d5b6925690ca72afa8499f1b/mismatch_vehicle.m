function [rate,terms] = mismatch_vehicle(x,wrench,time,p,m)
% Plant-only fluid terms, with nominal rigid body and hydrostatics reused.
current = p.current;
if m.levels(3)>0
    phase = m.currentFrequency*time+m.currentPhase;
    current = current+m.currentAmplitude.*sin(phase);
    dCurrent = m.currentAmplitude.*m.currentFrequency.*cos(phase);
end
if any(m.levels([1 3]))
    [R,~] = ned_kinematics(x(4:6));
end
if m.levels(1)>0
    relative = x(7:12)-[R'*current;zeros(3,1)];
    projected = m.dragMap*relative;
    crossDrag = m.dragMap'*(m.coupling*abs(projected).*projected);
    wrench = wrench-crossDrag;
    p.quadDrag = p.quadDrag.*m.quadMultiplier;
end
if m.levels(3)>0
    % Added mass reacts to the inertial change of current as well as rotation.
    wrench = wrench+p.MA(:,1:3)*(R'*dCurrent);
end
if nargout>1
    [rate,terms] = auv_dynamics(x,wrench,p,current);
else
    rate = auv_dynamics(x,wrench,p,current);
end
end
