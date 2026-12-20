function bounded = stage_e_limit(wrench,scale)
bounded = wrench/max(1,norm(wrench./scale)/.6);
end
