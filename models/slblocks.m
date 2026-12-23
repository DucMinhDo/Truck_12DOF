function blkStruct=slblocks

% blkStruct.Name = ['Process Control Experiments'];
% 
% blkStruct.OpenFcn = 'pcexp_2016;'
% 
%  blkStruct.MaskDisplay = 'disp(''Process\nControl\nExperiments'');';
% 
% Browser(1).Library = 'Single_Tank';
% Browser(1).Name    = 'Process Control Experiments';
% Browser(1).IsFlat  = 1;% Is this library "flat" (i.e. no subsystems)?
% 
% blkStruct.Browser = Browser;


 Browser(1).Library='Truck12DOF_Library';
 Browser(1).Name='Truck 12_DOF';
 blkStruct.Browser=Browser;
%  