function [pathData,dr_path]=pathTrackingSMC(x,r,Motion)
%#codegen
% Resolve CG displacement in the moving reference heading frame.
c=cos(r(5)); s=sin(r(5));
dx=x(8)-r(13); dy=x(7)-r(3);
along=c*dx+s*dy;
normal=-s*dx+c*dy;
heading=wrap_pi(x(6)-r(5));
normalRate=x(1)*sin(heading)+x(2)*cos(heading)-r(14)-r(6)*along;
e=[x(3)-r(6);heading;normal;normalRate];
[feedback,surface]=trackingFeedback(e,Motion.pathFeedback);
pathData=[surface;e];
dr_path=r(7)-feedback;
end
