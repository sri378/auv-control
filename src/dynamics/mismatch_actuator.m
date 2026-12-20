function [rate,produced] = mismatch_actuator(shaft,command,health,p,m)
if m.levels(2)==0
    [rate,produced] = thruster_model(shaft,command,health,p);
    return
end
command = min(max(command,p.thruster.low),p.thruster.high);
bound = p.thruster.high;
reverse = command<0;
bound(reverse) = -p.thruster.low(reverse);
target = sign(command).*bound.*(max(abs(command)-m.deadZone,0)./(bound-m.deadZone)).^m.exponent;
lag = p.thruster.lag+m.lagIncrement;
rate = min(max((target-shaft)./lag,-p.thruster.slew),p.thruster.slew);
produced = health.*shaft;
end
