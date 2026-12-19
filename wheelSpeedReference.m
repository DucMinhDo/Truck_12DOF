function omega = wheelSpeedReference(ref,delta,geometry)
%WHEELSPEEDREFERENCE Project nominal speeds onto the six wheel directions.
%#codegen
vx = ref(1);
rt = ref(6);
gamma = ref(8);
rs = ref(9);
side = [-0.5;0.5];
front = (vx + side*geometry.Tf*rt)*cos(delta) + rt*geometry.Lf*sin(delta);
rear = vx + side*geometry.Tr*rt;
trailer = vx*cos(gamma) + side*geometry.Ts*rs;
omega = max([front; rear; trailer],0)./geometry.radii;
end
