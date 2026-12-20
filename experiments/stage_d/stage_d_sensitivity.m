function stage_d_sensitivity(matchedPath,actuatorPath,out)
% Offline local observability on specified healthy, zero-latency development logs.
if nargin<3, out=fullfile('results','stage_d','sensitivity'); end
if ~isfolder(out), mkdir(out); end
files = [string(matchedPath),string(actuatorPath)];
profiles = ["Matched","Actuator"];
spectra = {}; fits = {}; checks = {}; confounds = {};
for f=1:2
    d=load(files(f),'log','physical','mismatch');
    p=d.physical; m=d.mismatch; a=d.log;
    assert(a.seed==8501 && ~a.case.fault && all(a.trueHealth==1,'all'));
    assert(~any(m.levels([1 3 4])) && m.levels(2)==3*(f-1));
    assert(all(a.deliveryAge_s(a.deliveryAge_s>=0)==0));
    if f==2
        writetable(healthy_tangent_coverage(a,p),fullfile(out,'healthy_tangent_coverage.csv'));
    end
    for finish=[3 13 24]
        ticks=find(a.imuEpoch & a.time>finish-2.4+1e-9 & a.time<=finish+1e-9);
        assert(numel(ticks)==240);
        [J,replayError,fdError]=sensor_jacobian(a,p,m,ticks,finish==3);
        % Project free initial pose, velocity, shaft and constant IMU bias.
        fixed=remove_span(J(:,1:30),J(:,31:56));
        E=fixed(:,1:8);
        L=fixed(:,9:16);
        shared=[sum(L,2),fixed(:,17:18)];
        scale=fixed(:,19);
        env=fixed(:,20:30);
        full=[E,shared,scale,env];
        named=["E"+(1:8),"LagShape","DeadZone","Exponent","Scale",...
            "Fx","Fy","Fz","Mx","My","Mz","CN","CE","CD","CurrentWave","Drag"];
        lengths=vecnorm(full);
        cosines=(full'*full)./max(lengths'*lengths,realmin);
        pairs=nchoosek(1:numel(named),2);
        confounds{end+1}=table(repmat(profiles(f),size(pairs,1),1),repmat(finish,size(pairs,1),1),...
            reshape(named(pairs(:,1)),[],1),reshape(named(pairs(:,2)),[],1),...
            cosines(sub2ind(size(cosines),pairs(:,1),pairs(:,2))),...
            'VariableNames',{'Profile','End_s','ColumnA','ColumnB','Cosine'}); %#ok<AGROW>
        Z=remove_span(E,[shared,scale,env]);
        Zind=remove_span(E,[L,fixed(:,17:19),env]);
        scaleRelErr=norm(scale-sum(E,2))/max(norm(scale),eps);
        assert(replayError<2e-8 && scaleRelErr<1e-8);
        if finish==3, assert(fdError<.01,'Full-window finite difference disagrees: %g',fdError); end
        checks{end+1}=table(profiles(f),finish,replayError,scaleRelErr,fdError,...
            'VariableNames',{'Profile','End_s','ShaftReplayError_N','ScaleNullRelativeError','DirectionalFDRelativeError'}); %#ok<AGROW>
        models={E,[E shared env],full,[E L fixed(:,17:19) env],Z,Zind};
        names=["Effectiveness","FixedScaleShared","FreeScaleShared","FreeScaleIndependentLags",...
            "ConditionalEffectShared","ConditionalEffectIndependentLags"];
        for k=1:numel(models)
            sv=svd(models{k},'econ');
            r=sum(sv>1e-8*sv(1));
            n=numel(sv);
            spectra{end+1}=table(repmat(profiles(f),n,1),repmat(finish,n,1),...
                repmat(names(k),n,1),(1:n)',sv,repmat(r,n,1),repmat(sv(1)/sv(r),n,1),...
                'VariableNames',{'Profile','End_s','Model','Index','SingularValue','Rank','NonzeroCondition'}); %#ok<AGROW>
        end
        for k=[1 2 3]
            Zs={E,Z,Zind};
            names2=["Effectiveness","ConditionalShared","ConditionalIndependentLags"];
            V=Zs{k};
            for i=1:8
                alt=setdiff(1:8,i);
                target=.70*V(:,i);
                amplitudes=min(1,max(0,(target'*V(:,alt))./max(sum(V(:,alt).^2,1),realmin)));
                [sep,idx]=min(vecnorm(target-V(:,alt).*amplitudes));
                fits{end+1}=table(profiles(f),finish,names2(k),i,norm(target),...
                    norm(V(:,i))/max(norm(E(:,i)),eps),alt(idx),amplitudes(idx),sep,...
                    'VariableNames',{'Profile','End_s','Model','Thruster','SingleVsHealthy',...
                    'RetainedFraction','NearestThruster','FittedLoss','NearestSeparation'}); %#ok<AGROW>
            end
        end
    end
end
writetable(vertcat(spectra{:}),fullfile(out,'spectra.csv'));
writetable(vertcat(fits{:}),fullfile(out,'separation.csv'));
writetable(vertcat(confounds{:}),fullfile(out,'correlations.csv'));
writetable(vertcat(checks{:}),fullfile(out,'checks.csv'));
end

function report=healthy_tangent_coverage(a,p)
% Offline mechanism test. What fraction of the physical healthy mismatch
% waveform lies outside the proposed nominal nuisance tangent?
m=mismatch_spec([0 0 0 0]); strong=mismatch_spec([0 3 0 0]);
shaft=zeros(8,1); T=zeros(8,18); F=zeros(6,13);
indices=find(a.imuEpoch); time=a.time(indices);
bank=zeros(6,13,numel(time)); j=0;
h=p.dt*p.period.imu; mix=1-exp(-h/p.obs.filterTime);
for k=1:numel(a.time)
    if a.imuEpoch(k)
        j=j+1;
        % Same axis scaling, filtering and centering as the baseline.
        Y=[p.B.*shaft',p.B*[sum(T(:,9:16),2),T(:,17:18),shaft],p.B*(shaft-a.produced(:,k))];
        F=F+mix*(Y./p.obs.scale-F);
        bank(:,:,j)=F;
    end
    if k<numel(a.time)
        [shaft,T]=shaft_step(shaft,T,a.command(:,k),p,m,strong);
    end
end
finish=[3;13;24]; before=zeros(3,1); after=before; remaining=before;
fitChannels=before;
for j=1:numel(finish)
    ticks=time>finish(j)-2.4+1e-9 & time<=finish(j)+1e-9;
    V=bank(:,:,ticks); V=V-mean(V,3);
    Z=reshape(permute(V,[1 3 2]),[],13)/sqrt(sum(ticks));
    physical=Z(:,13); nuisance=Z(:,9:12); e=Z(:,1:8);
    before(j)=norm(physical);
    after(j)=norm(remove_span(physical,nuisance));
    remaining(j)=after(j)/max(before(j),eps);
    fitChannels(j)=norm(remove_span(physical,e))/max(before(j),eps);
end
report=table(finish,before,after,remaining,fitChannels,'VariableNames', ...
    {'End_s','PhysicalResidualRMS','AfterSharedTangentRMS','RemainingNormFraction',...
     'RemainingAfterEightEffectivenessFraction'});
end

function result=remove_span(signal,nuisance)
[U,S,~]=svd(nuisance,'econ');
s=diag(S);
Q=U(:,s>max(size(nuisance))*eps(s(1)));
result=signal-Q*(Q'*signal);
end

function [J,replayError,fdError]=sensor_jacobian(a,p,m,ticks,checkFD)
% 1:8 effectiveness, 9:16 lag, 17 dead zone, 18 exponent, 19 scale,
% 20:25 steady body wrench, 26:28 mean NED current, 29 oscillatory current,
% 30 quadratic/cross drag, 31:42 initial x, 43:50 initial shaft, 51:56 IMU bias.
n=numel(ticks); cols=56;
imu=zeros(6,n,cols); aid=zeros(7*n,cols); used=0; sample=0;
M=p.massFactor\(p.massFactor'\eye(6));
h=p.dt; X=zeros(12,cols); X(:,31:42)=eye(12);
shaft=a.produced(:,ticks(1)); T=zeros(8,cols); T(:,43:50)=eye(8);
strong=mismatch_spec([3 3 3 0]);
replayError=0;
for k=ticks(1):ticks(end)
    x=a.truth(1:12,k); now=a.time(k);
    replayError=max(replayError,norm(shaft-a.produced(:,k),inf));
    [~,~,A,H]=auv_dynamics(x,zeros(6,1),p,p.current);
    G=wrench_jacobian(shaft,T,x,now,M,p,strong);
    if a.imuEpoch(k)
        sample=sample+1;
        Y=[H*X+G(1:3,:);X(10:12,:)];
        Y(:,51:56)=eye(6);
        imu(:,sample,:)=reshape(Y,6,1,cols);
        available=a.sensor(:,k);
        measurement=[X(7:9,:)/p.sensor.dvl;X(3,:)/p.sensor.depth;X(1:3,:)./p.sensor.usbl];
        select=repelem(available(2:4),[3;1;3]);
        rows=sum(select);
        aid(used+(1:rows),:)=measurement(select,:);
        used=used+rows;
    end
    if k==ticks(end), break, end
    [shaftNext,Tnext]=shaft_step(shaft,T,a.command(:,k),p,m,strong);
    % Endpoint trapezoid for the time-varying vehicle tangent equation.
    % The sensor response at each endpoint includes its direct force term.
    x2=a.truth(1:12,k+1);
    [~,~,A2]=auv_dynamics(x2,zeros(6,1),p,p.current);
    G2=wrench_jacobian(shaftNext,Tnext,x2,now+h,M,p,strong);
    X=(eye(12)-h/2*A2)\((eye(12)+h/2*A)*X+h/2*[zeros(6,cols);G+G2]);
    shaft=shaftNext; T=Tnext;
end
dt=h*p.period.imu;
time=(0:n-1)'*dt;
walkKernel=min(time,time');
Jimu=zeros(6*n,cols);
for j=1:6
    if j<=3, sigma=p.sensor.accel; walk=p.sensor.accelWalk;
    else, sigma=p.sensor.gyro; walk=p.sensor.gyroWalk; end
    lower=chol(sigma^2*eye(n)+walk^2*walkKernel,'lower');
    Jimu((j-1)*n+(1:n),:)=lower\reshape(imu(j,:,:),n,cols);
end
J=[Jimu;aid(1:used,:)];
fdError=NaN;
if checkFD
    % Compare one joint, physically admissible direction against a perturbed
    % open-loop RK4 plant simulation using its original nonlinear equations.
    q=zeros(cols,1); q(2)=-.7; q(9:16)=.5; q(17)=.4; q(18)=.3;
    epsilon=1e-5;
    pert=m; pert.levels(2)=3;
    pert.lagIncrement=m.lagIncrement+epsilon*.5*strong.lagIncrement;
    pert.deadZone=m.deadZone+epsilon*.4*strong.deadZone;
    pert.exponent=m.exponent+epsilon*.3*(strong.exponent-1);
    health=ones(8,1); health(2)=1-.7*epsilon;
    y=[a.truth(1:12,ticks(1));a.produced(:,ticks(1))];
    obsFD=zeros(6,n); j=0;
    for k=ticks(1):ticks(end)
        if a.imuEpoch(k)
            j=j+1;
            [~,base]=auv_dynamics(a.truth(1:12,k),p.B*a.produced(:,k),p,p.current);
            [~,test]=auv_dynamics(y(1:12),p.B*(health.*y(13:20)),p,p.current);
            obsFD(:,j)=[test.specificForce-base.specificForce;y(10:12)-a.truth(10:12,k)]/epsilon;
        end
        if k<ticks(end)
            y=mismatch_step(y,a.command(:,k),health,a.time(k),p,pert);
        end
    end
    expected=reshape(reshape(imu,6*n,cols)*q,6,n);
    sigma=[p.sensor.accel*ones(3,1);p.sensor.gyro*ones(3,1)];
    fdError=norm((expected-obsFD)./sigma,'fro')/norm(obsFD./sigma,'fro');
end
end

function G=wrench_jacobian(s,T,x,t,M,p,strong)
% Local force directions at a fixed nominal pose/velocity. Both cases are
% hydro/transport matched. Shared environmental templates are offline probes.
W=p.B*T;
W(:,1:8)=p.B.*s';
W(:,19)=p.B*s;
W(:,20:25)=diag([10 10 10 2 2 2]);
G=M*W;
[R,~]=ned_kinematics(x(4:6));
rel=x(7:12)-[R'*p.current;zeros(3,1)];
% In d(-biasWrench)/d current, both relative velocity and its rotating-body
% derivative change. Differentiate the full added-mass and drag terms.
Ccurrent=zeros(6,3);
offset=1e-5;
for j=1:3
    delta=zeros(3,1); delta(j)=offset;
    plus=auv_dynamics(x,zeros(6,1),p,p.current+delta);
    minus=auv_dynamics(x,zeros(6,1),p,p.current-delta);
    Ccurrent(:,j)=(plus(7:12)-minus(7:12))/(2*offset);
end
G(:,26:28)=.10*Ccurrent;
phase=strong.currentFrequency*t+strong.currentPhase;
G(:,29)=Ccurrent*(strong.currentAmplitude.*sin(phase))...
    + M*p.MA(:,1:3)*R'*(strong.currentAmplitude.*strong.currentFrequency.*cos(phase));
v=strong.dragMap*rel;
G(:,30)=-M*(p.quadDrag.*(strong.quadMultiplier-1).*abs(rel).*rel...
    +strong.dragMap'*(strong.coupling*abs(v).*v));
end

function [s2,T2]=shaft_step(s,T,command,p,m,strong)
% Differentiate the same clipped, sign-dependent RK4 shaft recursion.
command=min(max(command,p.thruster.low),p.thruster.high);
bound=p.thruster.high;
rev=command<0; bound(rev)=-p.thruster.low(rev);
z=m.deadZone; exponent=m.exponent; lag=p.thruster.lag+m.lagIncrement;
fraction=max(abs(command)-z,0)./(bound-z);
target=sign(command).*bound.*fraction.^exponent;
active=fraction>0;
D=zeros(size(T));
D(active,17)=target(active).*exponent.*(1./(bound(active)-z)-1./(abs(command(active))-z))*strong.deadZone;
D(active,18)=target(active).*log(fraction(active))*(strong.exponent-1);
h=p.dt;
[k1,d1]=slope(s,T);
[k2,d2]=slope(s+h*k1/2,T+h*d1/2);
[k3,d3]=slope(s+h*k2/2,T+h*d2/2);
[k4,d4]=slope(s+h*k3,T+h*d3);
s2=s+h*(k1+2*k2+2*k3+k4)/6;
T2=T+h*(d1+2*d2+2*d3+d4)/6;
    function [rate,change]=slope(y,V)
        raw=(target-y)./lag;
        rate=min(max(raw,-p.thruster.slew),p.thruster.slew);
        change=(D-V)./lag;
        change(:,9:16)=change(:,9:16)-diag(raw.*strong.lagIncrement./lag);
        change(abs(raw)>=p.thruster.slew,:)=0;
    end
end
