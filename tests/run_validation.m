function run_validation(logPath)
if nargin==0, logPath = fullfile('results','performance','validation_execution.log'); end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'src'));
setup_paths();
testPath = fullfile(root,'tests');
addpath(testPath);
cleanupPath = onCleanup(@() rmpath(testPath)); %#ok<NASGU>
folder = fileparts(logPath);
if ~isempty(folder) && ~isfolder(folder), mkdir(folder); end
diary(logPath);
cleanupDiary = onCleanup(@() diary('off')); %#ok<NASGU>
fprintf('\nValidation | MATLAB %s\n',version);
validation_suite(root);
end
