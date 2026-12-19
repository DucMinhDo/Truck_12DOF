function [ref12,ref18]=dlcSeries(t,Ts,c,mu,T,S,W,dlc)
%DLCSERIES Build tracking and full-state references on one time grid.
if nargin < 8, dlc = []; end
n=numel(t);
D=zeros(n,12);
g=zeros(n+2,1);
for i=1:n+2
    g(i)=severe_dlc_gamma((i-1)*Ts,c,mu,dlc);
end
gd=diff(g)/Ts;
for i=1:n
    [v,a,Y,dY,psi,r,k]=severe_dlc_reference(t(i),c,mu,dlc);
    [~,~,~,~,~,r1]=severe_dlc_reference(t(i)+Ts,c,mu,dlc);
    dr=clamp((r1-r)/Ts,-0.8,0.8);
    D(i,:)=[v a Y dY psi r dr g(i) r-gd(i) ...
        clamp(dr-(gd(i+1)-gd(i))/Ts,-1,1) k mu];
end
X=cumtrapz(t,D(:,1).*cos(D(:,5)));
% Heading follows the CG tangent, hence zero body-frame vy.
delta=atan(T.Lf*D(:,11));
ref18=truckStateReference(t,D,X,zeros(n,1),delta,T,S,W);
ref12=timeseries(D,t,'Name','ref12');
end
