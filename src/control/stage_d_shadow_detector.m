function decisions = stage_d_shadow_detector(command,residual,p)
% Causal replay of a shadow detector using commands and the frozen, filtered
% inverse-dynamics residual. Columns of command are consecutive plant ticks.
% Columns of residual are the corresponding IMU epochs, starting at zero.
stride = p.imuStride;
dt = p.dt*stride;
n = size(residual,2);
assert(size(command,1)==8 && isequal(size(residual),[6,n]) && ...
    size(command,2)==(n-1)*stride+1);
window = round(p.obs.window/dt);
rate = round(p.obs.interval/dt);
regressor = command_regressor(command,p,n);

d = zeros(floor((n-1)/rate),26);
latched = 0;
candidate = 0;
streak = 0;
row = 0;
for count = rate:rate:n-1
    if count < window, continue; end
    ix = (count-window+2):(count+1);
    y = residual(:,ix)./p.obs.scale;
    y = reshape(y-mean(y,2),[],1)/sqrt(window);
    G = regressor(:,:,ix);
    X = reshape(permute(G-mean(G,3),[1,3,2]),[],12)/sqrt(window);
    original = X(:,1:8);
    [U,S,~] = svd(X(:,9:12),'econ');
    singular = diag(S);
    nuisance = U(:,singular>max(size(X))*eps(singular(1)));
    y = y-nuisance*(nuisance'*y);
    Z = original-nuisance*(nuisance'*original);

    nominalSingular = svd(original,'econ');
    nominalMin = nominalSingular(end);
    energy = sum(Z.^2,1);
    rhs = y'*Z;
    loss = min(1,max(0,rhs./(energy+p.obs.ridge)));
    scores = sqrt(max(0,2*loss.*rhs-loss.^2.*energy));
    scores(sqrt(energy)<p.obs.minRms) = 0;
    [sorted,order] = sort(scores,'descend');
    winner = order(1);
    gap = sorted(1)-sorted(2);
    qualified = nominalMin>=p.obs.minSingular && sorted(1)>=p.obs.minScore ...
        && gap>=p.obs.minGap && loss(winner)>=p.obs.minLoss;
    if ~qualified
        candidate = 0;
        streak = 0;
    elseif winner==candidate
        streak = streak+1;
    else
        candidate = winner;
        streak = 1;
    end
    if latched==0 && streak>=p.obs.persistence, latched=candidate; end
    row = row+1;
    d(row,:) = [count*dt,winner,candidate,streak,latched,sorted(1),gap,nominalMin, ...
        norm(y),sqrt(energy(winner)),scores,loss];
end
names = ["Time_s","Winner","Candidate","Streak","Latched","Score","Gap","NominalSigmaMin", ...
    "ProjectedHealthyRMS","ProjectedWinnerRMS","Score"+(1:8),"Loss"+(1:8)];
decisions = array2table(d(1:row,:),'VariableNames',names);
end

function filtered = command_regressor(command,p,n)
% At time t the estimated thrust uses only commands issued strictly before t.
filtered = zeros(6,12,n);
shaft = zeros(8,4);
step = [1e-4,1e-3,1e-3];
lag = p.thruster.lag+[0,step(1),0,0];
slew = p.thruster.slew(:);
mix = 1-exp(-p.dt*p.imuStride/p.obs.filterTime);
for k=1:size(command,2)-1
    u = min(max(command(:,k),p.thruster.low),p.thruster.high);
    bound = p.thruster.high;
    rev = u<0;
    bound(rev) = -p.thruster.low(rev);
    dead = sign(u).*bound.*(max(abs(u)-step(2),0)./(bound-step(2)));
    power = sign(u).*bound.*(abs(u)./bound).^(1+step(3));
    target = [u,u,dead,power];
    shaft = rk4_step(@(s) min(max((target-s)./lag,-slew),slew),shaft,p.dt);
    if mod(k,p.imuStride)~=0, continue; end
    j = k/p.imuStride+1;
    base = p.B.*shaft(:,1)';
    nuisance = p.B*((shaft(:,2:4)-shaft(:,1))./step);
    G = [base,nuisance,sum(base,2)]./p.obs.scale;
    filtered(:,:,j) = filtered(:,:,j-1)+mix*(G-filtered(:,:,j-1));
end
end
