function setup_paths()
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root,'src')));
addpath(genpath(fullfile(root,'experiments')));
end
