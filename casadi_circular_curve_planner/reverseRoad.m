function r=reverseRoad(cfg)
% Two 60-degree turns, preserving the nominal total arc length.
cfg.turnAngle=pi/3;
r=buildCircularRoad(cfg);
r.connector=10;
r.secondStart=r.sArcEnd+r.connector;
r.secondEnd=r.secondStart+r.arcLength;
r.totalLength=r.secondEnd+r.exitLength;
r.finalHeading=0;
r.sPlot=linspace(0,r.totalLength,r.plotResolution);
[x,y,a,~,w]=reversePose(r.sPlot,r);
r.xCenterPlot=x; r.yCenterPlot=y;
r.xLeftPlot=x-w.*sin(a); r.yLeftPlot=y+w.*cos(a);
r.xRightPlot=x+w.*sin(a); r.yRightPlot=y-w.*cos(a);
end
