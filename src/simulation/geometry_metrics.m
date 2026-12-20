function output = geometry_metrics(c)
removed = (0:8)';
ranks = zeros(9,1);
singularValues = zeros(9,6);
condition = zeros(9,1);
positive = zeros(9,6);
negative = zeros(9,6);
banks = {1:4,5:8};
axesByBank = {[1 2 6],[3 4 5]};
for j = 1:9
    available = 1:8;
    available(available==removed(j)) = [];
    B = c.B(:,available);
    ranks(j) = rank(B);
    singularValues(j,:) = svd(B)';
    condition(j) = cond(B);
    for bank = 1:2
        thrusters = intersect(banks{bank},available);
        axes = axesByBank{bank};
        for i = 1:3
            [negative(j,axes(i)),positive(j,axes(i))] = ...
                isolated_axis(c.B(axes,thrusters),i,c.thruster.low(thrusters),c.thruster.high(thrusters));
        end
    end
end
axesNames = ["Surge_N","Sway_N","Heave_N","Roll_Nm","Pitch_Nm","Yaw_Nm"];
output = [table(removed,ranks,condition,'VariableNames',{'DisabledThruster','Rank','Condition'}), ...
          array2table(singularValues,'VariableNames',cellstr("S"+(1:6))), ...
          array2table(negative,'VariableNames',cellstr("Min"+axesNames)), ...
          array2table(positive,'VariableNames',cellstr("Max"+axesNames))];
end

function [minimum,maximum] = isolated_axis(B,index,low,high)
% A bank has two zero-wrench equality constraints when driving one axis.
% Enumerate vertices by fixing all but two commands at their bounds.
constraint = B(setdiff(1:3,index),:);
pairs = nchoosek(1:size(B,2),2);
minimum = 0;
maximum = 0;
for j = 1:size(pairs,1)
    free = pairs(j,:);
    C = constraint(:,free);
    if rcond(C)<1e-10
        continue
    end
    bound = setdiff(1:size(B,2),free);
    for corner = 0:2^numel(bound)-1
        u = low;
        atHigh = logical(bitget(repmat(uint8(corner),size(bound)),1:numel(bound)));
        u(bound(atHigh)) = high(bound(atHigh));
        u(free) = -(C\(constraint(:,bound)*u(bound)));
        if all(u>=low-1e-9 & u<=high+1e-9)
            value = B(index,:)*u;
            minimum = min(minimum,value);
            maximum = max(maximum,value);
        end
    end
end
end
