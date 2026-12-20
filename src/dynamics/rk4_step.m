function next = rk4_step(rhs, x, dt)
k1 = rhs(x);
k2 = rhs(x+dt*k1/2);
k3 = rhs(x+dt*k2/2);
k4 = rhs(x+dt*k3);
next = x+dt*(k1+2*k2+2*k3+k4)/6;
end
