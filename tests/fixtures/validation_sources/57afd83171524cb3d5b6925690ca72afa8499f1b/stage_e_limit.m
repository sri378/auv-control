function bounded = stage_e_limit(wrench,scale)
% Project onto the common 0.6-radius ball in nondimensional wrench units.
bounded = wrench/max(1,norm(wrench./scale)/.6);
end
