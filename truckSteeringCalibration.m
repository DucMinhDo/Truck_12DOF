function Steering = truckSteeringCalibration()
%#codegen
%% Equivalent front steering (12DOF only, 7DOF dry road calibration)
% Independent of TruckSim outputs. Speed in m/s and road-wheel angle in rad.
% Fitted to the 40-80 km/h acceleration and positive 1.3 deg pulse only.
% Offset represents net straight-line pull, not a change in heading.
% Set gain to 1 and bias to zeros for the original ideal steering.
Steering.gain = 0.8595;
Steering.speed = [0 11 16 19.5 22.2];
Steering.bias = deg2rad([0 0.0564 0.0463 0.03985 0.04465]);
end
