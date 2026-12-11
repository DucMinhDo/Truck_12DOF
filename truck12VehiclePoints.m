function [points, corners, offsets] = truck12VehiclePoints(x, cfg)
%TRUCK12VEHICLEPOINTS Eight body stations and both lateral edges at each.
% Same 18-state ordering as the plant: Y=x(7), X=x(8).
    t=cfg.parameters.Tractor; s=cfg.parameters.Trailer; b=cfg.body;
    eT=[cos(x(6));sin(x(6))]; eS=[cos(x(6)-x(5));sin(x(6)-x(5))];
    cg=[x(8);x(7)]; rear=cg-t.Lr*eT; hitch=cg-t.Lw*eT;
    points=[rear-b.tractorRearOverhang*eT,rear,cg+t.Lf*eT, ...
        cg+(t.Lf+b.frontOverhang)*eT,hitch+b.trailerFrontOverhang*eS, ...
        hitch-s.Lc*eS,hitch-s.Lr*eS,hitch-(s.Lr+b.trailerRearOverhang)*eS];
    nT=[-eT(2);eT(1)]; nS=[-eS(2);eS(1)];
    widths=[repmat(b.tractorWidth/2*nT,1,4),repmat(b.trailerWidth/2*nS,1,4)];
    corners=[points+widths,points-widths];
    h=t.Lr-t.Lw;
    offsets=[-b.tractorRearOverhang,0,t.Lf+t.Lr,t.Lf+t.Lr+b.frontOverhang, ...
        h+b.trailerFrontOverhang,h-s.Lc,h-s.Lr,h-s.Lr-b.trailerRearOverhang];
end
