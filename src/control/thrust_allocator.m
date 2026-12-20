function [command, info] = thrust_allocator(wrench, health, previous, dt, time, c, probeAmplitude)
if nargin < 7, probeAmplitude = c.alloc.probeAmplitude; end
B = c.B.*health';
G = B./c.alloc.scale;
target = wrench./c.alloc.scale;
weights = 1./max(health,0.18).^2;
regularization = c.alloc.lambda/100^2;
probe = c.alloc.probeModes*(probeAmplitude*sin(2*pi*c.alloc.probeFrequency*time));
low = max(c.thruster.low,previous-c.thruster.slew*dt);
high = min(c.thruster.high,previous+c.thruster.slew*dt);
if c.alloc.effort > 0
    % Independent effort and slew
    effort = c.alloc.effort/100^2;
    variation = c.alloc.variation/100^2;
    probeWeight = c.alloc.probePenalty/100^2;
    projector = (c.alloc.probeModes*c.alloc.probeModes')/4;
    H = G'*G+diag(effort*weights+variation)+probeWeight*projector;
    rhs = G'*target+variation*previous+probeWeight*probe;
    command = H\rhs;
else
    % Historical probe-centered regularization
    dualMap = G'./weights;
    command = probe+dualMap*((G*dualMap+regularization*eye(6))\(target-G*probe));
    H = G'*G+regularization*diag(weights);
    rhs = G'*target+regularization*weights.*probe;
end
gradientNorm = 0;
if any(command < low | command > high)
    [command,gradientNorm] = box_quadratic(H,rhs,low,high,command);
end
info.error = wrench-B*command;
info.residual = norm(info.error./c.alloc.scale);
info.infeasible = info.residual > 0.025;
info.kkt = gradientNorm;
end

function [u,kkt] = box_quadratic(H,rhs,low,high,unbounded)
u = min(max(unbounded,low),high);
active = zeros(size(u));
active(unbounded <= low) = -1;
active(unbounded >= high) = 1;
fixed = high-low < 1e-12;
active(fixed) = 1;
for iteration = 1:50
    free = active==0;
    direction = zeros(size(u));
    gradient = H*u-rhs;
    direction(free) = -H(free,free)\gradient(free);
    reach = inf(size(u));
    up = free & direction > 1e-12;
    down = free & direction < -1e-12;
    reach(up) = (high(up)-u(up))./direction(up);
    reach(down) = (low(down)-u(down))./direction(down);
    [step,blocker] = min(reach);
    u = min(max(u+min(step,1)*direction,low),high);
    if step < 1
        active(blocker) = sign(direction(blocker));
        continue
    end
    gradient = H*u-rhs;
    release = active.*gradient;
    release(fixed) = 0;
    [violation,slot] = max(release);
    kkt = max([violation;abs(gradient(free))]);
    if kkt < 1e-9
        return
    end
    active(slot) = 0;
end
error('AUV:AllocatorConvergence','Box QP did not reach KKT tolerance.');
end
