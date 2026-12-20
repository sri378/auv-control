function m = mismatch_spec(levels)
% [Hydrodynamics, actuator, current, sensor], each integer from 0 to 3.
arguments
    levels (1,4) double {mustBeInteger,mustBeInRange(levels,0,3)} = zeros(1,4)
end
m.levels = levels;
m.plantActive = any(levels(1:3));
m.sensorActive = levels(4)>0;
j = levels+1;
quad = [0 .12 .28 .50];
coupling = [0 12 28 52];
m.quadMultiplier = 1+quad(j(1))*[1;.7;1.1;.65;.8;.9];
m.coupling = coupling(j(1));
directions = [1 .45 .1 0 .25 -.15;-.4 1 .25 .3 0 .2; ...
              .15 -.3 1 -.2 .3 0; .35 -.2 .1 .25 -.1 1];
m.dragMap = (directions./vecnorm(directions,2,2)).*[1 1 1 .4 .4 .4];
lag = [0 .020 .040 .065];
deadZone = [0 2 4 7];
exponent = [1 1.07 1.15 1.27];
m.lagIncrement = lag(j(2))*[.8;1.2;1.05;.9;1;.85;1.1;.95];
m.deadZone = deadZone(j(2));
m.exponent = exponent(j(2));
amplitude = [0 .06 .13 .23];
m.currentAmplitude = amplitude(j(3))*[1;.75;.30];
m.currentFrequency = 2*pi./[32;43;57];
m.currentPhase = [.35;1.1;-.6];
delays = [0 0 0;.020 .020 .100;.060 .040 .300;.120 .080 .600];
loss = [0 0 0;.01 0 .03;.04 0 .08;.10 0 .20];
m.delay_s = delays(j(4),:);
m.loss = loss(j(4),:);
end
