oldPath = 'D:\Programs\Git\Truck_12DOF\';
newPath = 'D:\Code\MATLAB\Truck\Truck_12DOF\';

files = {
    'openloop.sim'
    'simfile.sim'
    'openloop.par'
};

for i = 1:numel(files)
    if isfile(files{i})
        content = fileread(files{i});

        if contains(content, oldPath)
            copyfile(files{i}, [files{i}, '.bak']);

            content = strrep(content, oldPath, newPath);

            fid = fopen(files{i}, 'w');
            fprintf(fid, '%s', content);
            fclose(fid);

            fprintf('Da sua: %s\n', files{i});
        else
            fprintf('Khong can sua: %s\n', files{i});
        end
    end
end