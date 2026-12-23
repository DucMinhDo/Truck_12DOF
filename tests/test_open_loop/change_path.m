function solver = change_path(folder)
% Cập nhật cấu hình theo vị trí dự án và bản TruckSim trên máy này.
% Nếu cài ở thư mục riêng, đặt TRUCKSIM_DATADIR (chứa Runs) hoặc
% TRUCKSIM_PROGDIR (chứa Programs) trong môi trường của máy đó.
if nargin==0, folder = fileparts(mfilename('fullpath')); end
project = fileparts(folder);
simFile = fullfile(folder,'openloop.sim');
parFile = fullfile(folder,'openloop.par');
nativeFile = fullfile(folder,'simfile.sim');
sim = fileread(simFile);
par = fileread(parFile);
native = '';
if isfile(nativeFile), native = fileread(nativeFile); end

% Nhận đúng mã Run, không chọn một file _all.par khác chỉ vì nó mới hơn.
[runDir,name,ext] = fileparts(valueOf(par,'PARSFILE'));
runFile = [name ext];
assert(endsWith(runFile,'_all.par','IgnoreCase',true),'Invalid PARSFILE in openloop.par');
version = valueOf(sim,'PRODUCT_VER');
dataName = ['TruckSim' version '_Data'];
progName = ['TruckSim' version '_Prog'];
roots = {folder,project,fileparts(project),getenv('ProgramFiles(x86)'), ...
    getenv('ProgramFiles'),fullfile(getenv('PUBLIC'),'Documents'), ...
    fullfile(getenv('USERPROFILE'),'Documents'),getenv('ProgramData')};
drives = java.io.File.listRoots();
for k = 1:numel(drives)
    base = char(drives(k).getPath());
    roots = [roots,{base,fullfile(base,'Program Files (x86)'),fullfile(base,'Program Files')}]; %#ok<AGROW>
end
roots = unique(roots(~cellfun(@isempty,roots)),'stable');
dataRoots = {folder,project,valueOf(sim,'DATADIR'),fileparts(runDir), ...
    valueOf(native,'DATADIR'),fileparts(fileparts(valueOf(native,'INPUT')))};
progRoots = {valueOf(sim,'PROGDIR'),valueOf(native,'PROGDIR')};
for k = 1:numel(roots)
    dataRoots{end+1} = fullfile(roots{k},dataName); %#ok<AGROW>
    progRoots{end+1} = fullfile(roots{k},progName); %#ok<AGROW>
end
data = locate('TRUCKSIM_DATADIR',dataRoots,fullfile('Runs',runFile));
solverSub = fullfile('Programs','solvers','Matlab84+');
prog = locate('TRUCKSIM_PROGDIR',progRoots,fullfile(solverSub,'Solver_SF.slx'));
solver = fullfile(prog,solverSub);
assert(isfile(fullfile(solver,['vs_sf2.' mexext])),'Missing TruckSim solver in %s',solver);

% Chỉ đổi trường đường dẫn. Giữ nguyên tham số, số cổng và thứ tự EXPORT.
common = {'DATADIR',[data filesep]; 'PROGDIR',[prog filesep]; ...
          'RESOURCEDIR',[fullfile(prog,'Resources') filesep]};
fields = {'FILEBASE','INPUT','ECHO','FINAL','LOGFILE','ERDFILE','ANIFILE'};
newSim = relocateSim(sim,common,fields,folder);
newPar = updateFields(par,{'PARSFILE',fullfile(data,'Runs',runFile)});
if ~isempty(native)
    % simfile.sim do TruckSim tạo có thể thuộc một Run khác.
    [~,stem,ext] = fileparts(valueOf(native,'INPUT'));
    if strcmpi([stem ext],runFile)
        newNative = relocateSim(native,common,fields,fullfile(data,'Runs'));
        saveChanged(nativeFile,native,newNative);
    end
end
saveChanged(parFile,par,newPar);
saveChanged(simFile,sim,newSim);
fprintf('Project: %s\nTruckSim data: %s\nTruckSim solver: %s\n',folder,data,solver);
end

function text = relocateSim(text,common,fields,folder)
text = updateFields(text,common);
for k = 1:numel(fields)
    key = fields{k};
    [~,stem,ext] = fileparts(valueOf(text,key));
    text = updateFields(text,{key,fullfile(folder,[stem ext])});
end
end

function root = locate(variable,roots,required)
override = getenv(variable);
if ~isempty(override), roots = {override}; end
for k = 1:numel(roots)
    root = regexprep(roots{k},'[\\/]+$','');
    if ~isempty(root) && isfile(fullfile(root,required)), return; end
end
error('change_path:MissingFile', ...
    'Không tìm thấy %s. Kiểm tra bộ dữ liệu/cài đặt hoặc đặt %s.',required,variable);
end

function value = valueOf(text,key)
token = regexp(text,['(?mi)^' key '[ \t]+([^\r\n]+)'],'tokens','once');
value = '';
if ~isempty(token), value = strrep(strtrim(token{1}),'"',''); end
end

function text = updateFields(text,fields)
for k = 1:size(fields,1)
    key = fields{k,1};
    [first,last] = regexp(text,['(?mi)^' key '[ \t]+[^\r\n]+'],'once');
    assert(~isempty(first),'Missing TruckSim field %s',key);
    text = [text(1:first-1) key ' ' fields{k,2} text(last+1:end)];
end
end

function saveChanged(file,old,new)
if strcmp(old,new), return; end
backup = [file '.bak'];
if ~isfile(backup), copyfile(file,backup); end
temp = tempname(fileparts(file));
fid = fopen(temp,'w','n','UTF-8');
assert(fid>=0,'Cannot write %s',temp);
written = fprintf(fid,'%s',new);
status = fclose(fid);
assert(written>0 && status==0 && strcmp(fileread(temp),new),'Cannot verify %s',temp);
movefile(temp,file);
end
