function row = stage_c_ellipsoid_coverage(log,c)
% Fraction inside the single-sided chi-square 95% ellipsoid.
tick=log.imuEpoch;
dof=18-3*ismember(c.stageC.arm,["D","E"]);
row.NEESEllipsoid95=inside(log.nees(tick),dof);
names=["Position","Velocity","Attitude"];
for j=1:3
    row.(names(j)+"Ellipsoid95")=inside(log.commonNEES(j,tick),3);
end
names=["DVL","Depth","USBL"];
for j=1:3
    dim=3-2*(j==2);
    row.(names(j)+"Ellipsoid95")=inside(log.nis(j+1,log.sensor(j+1,:)),dim);
end
end
function fraction=inside(values,dimension)
fraction=mean(values<=2*gammaincinv(.95,dimension/2));
end
