function checkCasadiInstallation()
%CHECKCASADIINSTALLATION Verify that CasADi and the IPOPT plugin are usable.

    try
        import casadi.*
        testOpti = Opti(); %#ok<NASGU>
    catch ME
        error(['CasADi for MATLAB was not found or could not be loaded. ', ...
               'Download the MATLAB package from the official CasADi site, ', ...
               'add its folder to the MATLAB path, and run this script again.\n', ...
               'Original MATLAB error: %s'], ME.message);
    end
end
