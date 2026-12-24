function prepareHitchValidation(v0)
% Reuse the TruckSim run and wheel exports verified in test_open_loop.
% Keep solver outputs separate from the open-loop test and native simfile.
source = fullfile(fileparts(mfilename('fullpath')),'test_open_loop');
paths = setup_paths();
work = fullfile(paths.build,'trucksimPaper');
if ~isfolder(work), mkdir(work); end
copyfile(fullfile(source,'openloop.par'),work);
copyfile(fullfile(source,'openloop.sim'),work);
addpath(change_path(work));
source = work;
par = fileread(fullfile(source,'openloop.par'));
sim = fileread(fullfile(source,'openloop.sim'));
run = regexp(par,'(?m)^PARSFILE[ \t]+([^\r\n]+)','tokens','once');
assert(~isempty(run) && isfile(run{1}),'TruckSim run missing. Check test_open_loop/openloop.par.');
folder = fullfile(paths.root,'hitchValidationRun');
if ~isfolder(folder), mkdir(folder); end
base = fullfile(folder,'validation');
speed = 3.6*v0;
fid = fopen([base '.par'],'wt');
assert(fid>=0,'Cannot create TruckSim validation parameters.');
fprintf(fid,'PARSFILE\nPARSFILE %s\nOPT_SC 0\nSPEED %.15g\nSV_VXS %.15g\n',run{1},speed,speed);
fprintf(fid,'EXPORT Yaw\nEXPORT Xo\nEXPORT AVy_L1\nEXPORT AVy_R1\nEXPORT AVy_L2\nEXPORT AVy_R2\nEXPORT AVy_L3\nEXPORT AVy_R3\n');
fprintf(fid,'EXPORT Fz_L1\nEXPORT Fz_R1\nEXPORT Fz_L2\nEXPORT Fz_R2\nEXPORT Fz_L3\nEXPORT Fz_R3\nEND\n');
fclose(fid);
fid = fopen([base '.sim'],'wt');
assert(fid>=0,'Cannot create TruckSim validation configuration.');
fprintf(fid,'SIMFILE\nFILEBASE %s\nINPUT %s.par\nECHO %s_echo.par\nFINAL %s_end.par\n',base,base,base,base);
fprintf(fid,'LOGFILE %s_log.txt\nERDFILE %s.erd\nANIFILE %s_anim.par\n',base,base,base);
for key = {'PROGDIR','RESOURCEDIR','DATADIR','PRODUCT_ID','PRODUCT_VER','VEHICLE_CODE','EXT_MODEL_STEP','PORTS_IMP'}
    line = regexp(sim,['(?m)^' key{1} '[ \t]+[^\r\n]+'],'match','once');
    fprintf(fid,'%s\n',line);
end
fprintf(fid,'PORTS_EXP 1,62\nEND\n');
fclose(fid);
end
