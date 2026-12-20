function [correction,state] = stage_e_dob(state,velocity,biasWrench,nominalInterval,M,scale,dt,timeConstant)
if nargin<8, timeConstant=.35; end
if isempty(state)
    filtered = zeros(6,1);
else
    residual = M*((velocity-state.velocity)/dt) + ...
        (biasWrench+state.biasWrench)/2 - nominalInterval;
    alpha = 1-exp(-dt/timeConstant);
    filtered = stage_e_limit(state.filtered+alpha*(residual-state.filtered),scale);
end
state = struct('velocity',velocity,'biasWrench',biasWrench,'filtered',filtered);
correction = -filtered;
end
