function state = stage_e_pi(state,error,c,dt,previousAllocationError)
% Bounded inner-loop integral in the body wrench coordinates of the allocator.
if isempty(state), state = zeros(6,1); end
increment = c.M*((c.velocityGain/2).*error);
state = stage_e_limit(state+dt*(increment-previousAllocationError/.25),c.alloc.scale);
end
