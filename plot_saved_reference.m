function figures = plot_saved_reference(referenceFile)
%PLOT_SAVED_REFERENCE Redraw a saved OCP plan without initialization/optimization.
% plot_saved_reference defaults to reference_scenario_12.mat beside this file.
% plot_saved_reference("path/to/reference.mat") selects another saved result.
    arguments
        referenceFile (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
            'reference_scenario_12.mat')
    end
    if ~isfile(referenceFile)
        error('Truck12Reference:MissingFile', ...
            'Reference file not found: %s. Run prepare_reference.m first.', referenceFile);
    end
    saved = load(referenceFile, 'truck12_plan');
    if ~isfield(saved, 'truck12_plan') || isempty(saved.truck12_plan)
        error('Truck12Reference:MissingPlan', ...
            'This file has no OCP plan. Select a saved scenario-12 reference.');
    end
    figures = plotTruck12States(saved.truck12_plan);
end
