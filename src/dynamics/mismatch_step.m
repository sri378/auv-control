function next = mismatch_step(state,command,health,time,p,m)
h = p.dt;
k1 = rhs(state,time);
k2 = rhs(state+h*k1/2,time+h/2);
k3 = rhs(state+h*k2/2,time+h/2);
k4 = rhs(state+h*k3,time+h);
next = state+h*(k1+2*k2+2*k3+k4)/6;

    function dy = rhs(y,t)
        [shaftRate,produced] = mismatch_actuator(y(13:20),command,health,p,m);
        dy = [mismatch_vehicle(y(1:12),p.B*produced,t,p,m);shaftRate];
    end
end
