function [sys,x0,str,ts] = ESO_Sfun(~,x,u,flag,ESO)
%ESO_SFUN Continuous five-channel ESO for [vx, rt, rs, pt, ps].
% Inputs [y; f] and interleaved states [z1(1); z2(1); ...; z1(5); z2(5)].
% Outputs [z1; dHat; innovation]. The selector uses channels 6 through 10.
switch flag
    case 0
        sizes = simsizes;
        sizes.NumContStates = 10;
        sizes.NumDiscStates = 0;
        sizes.NumOutputs = 15;
        sizes.NumInputs = 10;
        sizes.DirFeedthrough = 1;
        sizes.NumSampleTimes = 1;
        sys = simsizes(sizes);
        x0 = ESO.z0;
        str = [];
        ts = [0 0];
        assert(isequal(size(x0),[10 1]) && isequal(size(ESO.wo),[5 1]) ...
            && isequal(size(ESO.dLim),[5 1]), 'Invalid ESO dimensions.');
    case {1,3}
        z1 = x(1:2:9);
        z2 = x(2:2:10);
        innovation = u(1:5) - z1;
        dHat = min(max(z2,-ESO.dLim),ESO.dLim);
        if flag == 3
            sys = [z1; dHat; innovation];
            return
        end
        dz1 = u(6:10) + dHat + 2*ESO.wo.*innovation;
        dz2 = ESO.wo.^2 .* innovation;
        % Freeze only an outward derivative at a disturbance limit.
        dz2(abs(z2) >= ESO.dLim & z2.*dz2 > 0) = 0;
        sys = reshape([dz1.'; dz2.'],10,1);
    case {2,4,9}
        sys = [];
    otherwise
        error('ESO_Sfun:InvalidFlag','Unsupported flag %d',flag);
end
end
