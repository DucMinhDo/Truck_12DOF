function setupCasadi()
if exist('casadi.Opti','class')~=8
    location = getenv('CASADI_MATLAB_PATH');
    if isempty(location), location = fullfile(fileparts(matlabroot),'Casadi'); end
    if isfolder(location), addpath(location); end
end
checkCasadiInstallation();
end
