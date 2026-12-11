function [sys,x0,str,ts] = ESO_Sfun(t,x,u,flag, ESO)
% ESO5_Truck_Sfun - Level-1 MATLAB S-function, discrete 5-channel ESO.
% Inputs u(1:5) yMeas, u(6:10) fModel, u(11) scenario_id.
% Outputs sys = [eso_next(10); dhat5(5); eObs5(5); z1hat5(5)] (25x1).
% Stored discrete state x = [z1_vx;d_vx;z1_rt;d_rt;z1_rs;d_rs;
%                             z1_dphi_t;d_dphi_t;z1_dphi_s;d_dphi_s].
% Matches the one-step-ahead outputs of the ESO section in eso_smc.m.
switch flag
    case 0
        [sys,x0,str,ts] = mdlInitializeSizes(ESO);
    case 1
        y = u(1:5); f = u(6:10);
        wo = [5;0.07;0.07;0.07;0.06];
        dLim = [12;5;2;12;12];
        dx = zeros(10,1);
        for i=1:5
            iz=2*i-1; id=2*i;
            d = min(max(x(id),-dLim(i)),dLim(i));
            e = y(i)-x(iz);
            dx(iz) = f(i)+d+2*wo(i)*e;
            dd = wo(i)^2*e;
            % Projected dynamics: prevent disturbance state windup.
            if (x(id)>=dLim(i) && dd>0) || (x(id)<=-dLim(i) && dd<0)
                dd = 0;
            end
            dx(id)=dd;
        end
        sys=dx;
    case 2
        sys = [];
    case 3
        sys = mdlOutputs(t,x,u);
    case 4
        sys = [];
    case 9
        sys = [];
    otherwise
        error('ESO5_Truck_Sfun:InvalidFlag','Unsupported flag %d',flag);
end
end

function [sys,x0,str,ts] = mdlInitializeSizes(ESO)
        s = simsizes;
        s.NumContStates = 10;
        s.NumDiscStates = 0;
        s.NumOutputs = 15;
        s.NumInputs = 10;
        s.DirFeedthrough = 1;
        s.NumSampleTimes = 1;
        sys = simsizes(s);
        x0 = ESO.z0;
        assert(numel(x0)==10,'z0 must be a 10-element vector');
        str = [];
        ts = [0 0];
end


function sys = mdlOutputs(t,x,u)
        y = u(1:5);
        dLim = [12;5;2;12;12];
        z1 = x(1:2:9);
        dhat = min(max(x(2:2:10),-dLim),dLim);
        sys = [z1;dhat;y-z1];
end
