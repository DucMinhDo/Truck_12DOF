%% main_plan_circular_curve.m
% CasADi trajectory planning for a tractor-semitrailer on a circular curve.
% This script plans an open-loop geometric trajectory only; it does not
% contain a path-tracking controller.
%
% Required software:
%   - MATLAB
%   - CasADi for MATLAB with IPOPT available
%
% All helper functions are stored in separate .m files in this folder.

clc; close all; % Preserve the shared 12DOF parameter workspace.

scriptFolder = fileparts(mfilename('fullpath'));
if ~isempty(scriptFolder)
    addpath(scriptFolder);
end

cfg = defaultPlannerParameters(Tractor,Trailer,Body,Motion,Sim,PlannerDefaults);

% If CasADi is not already on the MATLAB path, set this field, for example:
% cfg.casadiPath is inherited from PlannerDefaults; override here if needed.
if ~isempty(cfg.casadiPath)
    addpath(cfg.casadiPath);
end

checkCasadiInstallation();
road = buildCircularRoad(cfg.road);

fprintf('Building and solving the CasADi trajectory-planning problem...\n');
[result, diagnostics] = solveCircularCurveOCP(cfg, road);

fprintf('\n===== SOLUTION SUMMARY =====\n');
fprintf('IPOPT return status         : %s\n', diagnostics.returnStatus);
fprintf('Objective value             : %.6g\n', diagnostics.objective);
fprintf('Maximum |steering angle|    : %.3f deg\n', diagnostics.maxSteeringDeg);
fprintf('Maximum |articulation angle|: %.3f deg\n', diagnostics.maxArticulationDeg);
fprintf('Minimum speed               : %.3f m/s\n', diagnostics.minSpeed);
fprintf('Maximum speed               : %.3f m/s\n', diagnostics.maxSpeed);
fprintf('Maximum road-envelope use   : %.1f %%\n', 100*diagnostics.maxRoadUsageRatio);

[ref12, referenceInfo] = exportTruck12Reference(result,cfg,Sim,mu_road);
ref18 = truckStateReference(ref12.Time,ref12.Data,referenceInfo.Xcg, ...
    referenceInfo.vyKinematic,referenceInfo.delta,Tractor,Trailer,Wheel);
ref = ref18;
plotPlanningResults(result, cfg, road);

% Dedicated plots for longitudinal speed, longitudinal acceleration,
% lateral acceleration and total acceleration.
plotVehicleSpeedAcceleration(result, cfg);

if cfg.visual.enableAnimation
    animateCircularTurn(result, cfg, road);
end
