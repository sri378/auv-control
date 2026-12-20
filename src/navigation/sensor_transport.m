function [packet,q,age] = sensor_transport(packet,q,p,m,seed,n)
% Acquisition-indexed packet loss
names = {'dvl','depth','usbl'};
if isempty(q)
    delay = round(m.delay_s/p.dt);
    assert(all(abs(delay*p.dt-m.delay_s)<1e-12) && all(mod(delay,p.period.imu)==0));
    stream = RandStream('mt19937ar','Seed',mod(seed+1198237,2^32));
    q = struct('delay',delay,'kept',rand(stream,3,n+1)>=m.loss', ...
        'dvl',nan(3,n+1),'depth',nan(1,n+1),'usbl',nan(3,n+1));
end
k = packet.tick+1;
age = -ones(3,1);
for j = 1:3
    key = names{j};
    if ~isempty(packet.(key)) && q.kept(j,k)
        q.(key)(:,k) = packet.(key);
    end
    packet.(key) = [];
    src = k-q.delay(j);
    if src>0 && isfinite(q.(key)(1,src))
        packet.(key) = q.(key)(:,src);
        age(j) = (k-src)*p.dt;
    end
end
end
