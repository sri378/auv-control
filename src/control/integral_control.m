function state = integral_control(state,error,c,dt,previousAllocationError)
% Bounded body-wrench integral
if isempty(state), state = zeros(6,1); end
increment = c.M*((c.velocityGain/2).*error);
state = stage_e_limit(state+dt*(increment-previousAllocationError/.25),c.alloc.scale);
end
