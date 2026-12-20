function cases = scenarios()
labels = ["Nominal","Actuator failure","USBL dropout","Combined standard","Combined adaptive"];
for j = 1:5
    cases(j) = struct('id',string(char('A'+j-1)),'label',labels(j), ...
        'fault',ismember(j,[2 4 5]),'dropout',j>=3, 'adaptive',j==5, ...
        'faultTime',15,'faultIndex',2,'loss',0.70,'dropoutTimes',[22 27]); %#ok<AGROW>
end
end
