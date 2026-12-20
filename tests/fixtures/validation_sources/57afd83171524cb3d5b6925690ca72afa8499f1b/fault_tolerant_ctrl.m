function [wrench,velocityError,biasWrench] = fault_tolerant_ctrl(estimate, ref, c)
% Outer pose feedback generates velocity targets. Inner feedback commands acceleration.
x = estimate(1:12);
[~,model] = auv_dynamics(x,zeros(6,1),c,c.modelCurrent);
[Rref,~] = ned_kinematics(ref.pose(4:6));
relativeRotation = model.R'*Rref;
positionError = ref.pose(1:3)-x(1:3);
angleError = wrap_angle(ref.pose(4:6)-x(4:6));
vTarget = model.R'*(ref.velocity+c.positionGain.*positionError);
wTarget = model.T\(ref.eulerRate+c.attitudeGain.*angleError);
w = x(10:12);
vFF = model.R'*ref.accel-skew(w)*(model.R'*ref.velocity);
wFF = relativeRotation*ref.angularAccel-skew(w)*(relativeRotation*ref.omega);
velocityError = [vTarget;wTarget]-x(7:12);
wrench = c.M*([vFF;wFF]+c.velocityGain.*velocityError) ...
         +model.biasWrench;
biasWrench = model.biasWrench;
end
