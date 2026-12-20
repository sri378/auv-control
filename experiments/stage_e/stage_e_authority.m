function row = stage_e_authority(log,c,plant,mismatch)
% Offline truth-only diagnostic. Compare each post-onset hold's request to
% attainable body wrench at the END of that hold. No look-ahead in control.
stride = c.period.control;
k = 1:stride:numel(log.time)-stride;
k = k(log.time(k)>=log.case.faultTime);
k = k(all(log.trueHealth(:,k)==log.trueHealth(:,k+stride),1));
assert(~isempty(k),'No complete constant-health post-onset control intervals.');
h = log.trueHealth(:,k);
assert(all(h(:)>0),'Reconstructing shaft from produced thrust requires positive health.');
shaft = log.produced(:,k)./h;
prior = log.command(:,max(1,k-1));
prior(:,k==1) = 0;
t = plant.thruster;
holdTime = stride*c.dt;
uLow = max(c.thruster.low,prior-c.thruster.slew*holdTime);
uHigh = min(c.thruster.high,prior+c.thruster.slew*holdTime);
staticLow = max(t.low,c.thruster.low);
staticHigh = min(t.high,c.thruster.high);
sLow = endpoint(shaft,uLow,t,mismatch,c.dt,stride);
sHigh = endpoint(shaft,uHigh,t,mismatch,c.dt,stride);
sNext = endpoint(shaft,log.command(:,k),t,mismatch,c.dt,stride);
modelDifference = c.B*(h.*sNext)-log.actualWrench(:,k+stride);
row.EndpointReconstructionMax = max(abs(modelDifference),[],'all');
assert(row.EndpointReconstructionMax<1e-7,'Offline shaft propagation disagrees with plant.');
scaledMap = c.B./c.alloc.scale;
request = log.wrench(:,k)./c.alloc.scale;
static = distance_to_set(request,scaledMap,h.*target(staticLow,t,mismatch), ...
                         h.*target(staticHigh,t,mismatch));
step = distance_to_set(request,scaledMap,h.*sLow,h.*sHigh);
actual = vecnorm(request-log.actualWrench(:,k+stride)./c.alloc.scale);
% Remove only allocator command slew for this intervention. Shaft lag and
% physical shaft rate still apply. Compare nested distances sample by sample.
freeLow = endpoint(shaft,staticLow,t,mismatch,c.dt,stride);
freeHigh = endpoint(shaft,staticHigh,t,mismatch,c.dt,stride);
free = distance_to_set(request,scaledMap,h.*freeLow,h.*freeHigh);
assert(all(static<=free+1e-8 & free<=step+1e-8 & step<=actual+1e-8), ...
    'Offline attainable sets fail nesting or exclude the commanded endpoint.');
row.AuthoritySamples = numel(k);
row.StaticDistanceRMS = sqrt(mean(static.^2));
row.StaticOutsideFraction = mean(static>1e-8);
row.FreeCommandStepDistanceRMS = sqrt(mean(free.^2));
row.StepDistanceRMS = sqrt(mean(step.^2));
row.StepOutsideFraction = mean(step>1e-8);
row.ActualEndpointErrorRMS = sqrt(mean(actual.^2));
row.StaticCommandLimitFraction = mean(any(abs(log.command(:,k)-c.thruster.high)<1e-7 | ...
    abs(log.command(:,k)-c.thruster.low)<1e-7,1));
row.CommandSlewLimitFraction = mean(any(abs(log.command(:,k)-prior)>=c.thruster.slew*holdTime-1e-7,1));
end

function goal = target(u,t,m)
u = max(t.low,min(t.high,u));
if m.levels(2)==0
    goal = u;
else
    % Signed static map evaluated per thruster and column.
    goal = t.high.*(max(u-m.deadZone,0)./(t.high-m.deadZone)).^m.exponent ...
        + t.low.*(max(-u-m.deadZone,0)./(-t.low-m.deadZone)).^m.exponent;
end
end

function shaft = endpoint(shaft,u,t,m,dt,substeps)
goal = target(u,t,m);
lag = t.lag;
if m.levels(2)>0, lag = lag+m.lagIncrement; end
rate = @(s) min(t.slew,max(-t.slew,(goal-s)./lag));
for j=1:substeps
    a = rate(shaft);
    b = rate(shaft+dt*a/2);
    d = rate(shaft+dt*b/2);
    e = rate(shaft+dt*d);
    shaft = shaft+(dt/6)*(a+2*b+2*d+e);
end
end

function dist = distance_to_set(q,G,lo,hi)
% The layout separates into horizontal and vertical four-thruster banks.
groups = {[1 2 6],1:4; [3 4 5],5:8};
sq = zeros(1,size(q,2));
for bank=1:2
    axes = groups{bank,1};
    channels = groups{bank,2};
    assert(all(G(setdiff(1:6,axes),channels)==0,'all'));
    A = G(axes,channels);
    mid = (lo(channels,:)+hi(channels,:))/2;
    width = (hi(channels,:)-lo(channels,:))/2;
    centered = q(axes,:)-A*mid;
    % For a 3D four-generator zonotope, each pair i,j spans the two
    % opposite support parallelograms. Minimize over each face and its edges.
    pairs = nchoosek(1:4,2);
    inside = true(1,size(q,2));
    best = inf(1,size(q,2));
    for f=1:size(pairs,1)
        ij = pairs(f,:);
        face = A(:,ij);
        normal = cross(face(:,1),face(:,2));
        normal = normal/norm(normal);
        signs = sign(normal'*A);
        rest = setdiff(1:4,ij);
        assert(all(abs(normal'*A(:,rest))>1e-12),'Degenerate 3D thruster geometry.');
        center = A(:,rest)*(signs(rest)'.*width(rest,:));
        radius = normal'*center;
        inside = inside & (abs(normal'*centered)<=radius+1e-12);
        for side=[-1,1]
            rel = centered-side*center;
            range = width(ij,:);
            coords = face\rel;
            interior = all(abs(coords)<=range,1);
            planeDist = (normal'*rel).^2;
            best(interior) = min(best(interior),planeDist(interior));
            for fixed=1:2
                moving = 3-fixed;
                v = face(:,moving);
                for signEnd=[-1,1]
                    fromEdge = rel-signEnd*face(:,fixed).*range(fixed,:);
                    along = (v'*fromEdge)/(v'*v);
                    along = max(-range(moving,:),min(range(moving,:),along));
                    best = min(best,sum((fromEdge-v.*along).^2,1));
                end
            end
        end
    end
    best(inside) = 0;
    sq = sq+best;
end
dist = sqrt(sq);
end
