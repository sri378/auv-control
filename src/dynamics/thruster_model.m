function [rate, produced] = thruster_model(shaftThrust, command, effectiveness, c)
command = min(max(command,c.thruster.low),c.thruster.high);
rate = min(max((command-shaftThrust)/c.thruster.lag,-c.thruster.slew),c.thruster.slew);
produced = effectiveness.*shaftThrust;
end
