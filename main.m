%% Initialize simulation using an already generated reference (no optimizer).
close all; clear; clc;
reference_para;

if ~isfile(referenceFile)
    error('Truck12Reference:MissingFile', ...
        'Reference file not found: %s. Run prepare_reference.m first.', referenceFile);
end
savedReference = load(referenceFile, 'ref12_ts', 'truck12_plan', 'referenceInputs');
if ~isfield(savedReference, 'referenceInputs') || ...
        ~isequaln(savedReference.referenceInputs, referenceInputs)
    error('Truck12Reference:StaleFile', ...
        'Reference inputs changed. Run prepare_reference.m again: %s', referenceFile);
end
if ~isfield(savedReference, 'ref12_ts') || ...
        ~isa(savedReference.ref12_ts, 'timeseries') || ...
        ~isfield(savedReference, 'truck12_plan')
    error('Truck12Reference:InvalidFile', ...
        'Invalid reference file. Run prepare_reference.m again: %s', referenceFile);
end
ref12_ts = savedReference.ref12_ts;
ref = ref12_ts;
truck12_plan = savedReference.truck12_plan;
clear savedReference;
