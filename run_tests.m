function run_tests(logPath)
arguments
    logPath (1,1) string = ""
end
root = fileparts(mfilename('fullpath'));
directory = pwd;
matlabPath = path;
workspace = tempname;
mkdir(workspace);
finish = onCleanup(@() restore_environment(directory,matlabPath,workspace)); %#ok<NASGU>
cd(root);
addpath(fullfile(fileparts(mfilename('fullpath')),'src'));
setup_paths();
if strlength(logPath)>0
    folder = fileparts(logPath);
    if strlength(folder)>0 && ~isfolder(folder), mkdir(folder); end
    diary(logPath);
    closeDiary = onCleanup(@() diary('off')); %#ok<NASGU>
end

stageC = "49757572ddfab88683824e3cbf6a47975c5e0ac2";
stageD = "01efe588a6ec3dc8b210947861f8fb874bfb3ffb";
stageE = "57afd83171524cb3d5b6925690ca72afa8499f1b";
archive_alias(stageC,"stage_c_replay","stage_c_replay_frozen",workspace);
archive_alias(stageC,"simulate_case","simulate_case_frozen",workspace, ...
    ["stage_c_replay","stage_c_replay_frozen"]);
archive_alias(stageD,"simulate_case","stage_e_stage_d_simulate",workspace, ...
    ["fault_tolerant_ctrl","stage_e_stage_d_controller"]);
archive_alias(stageD,"fault_tolerant_ctrl","stage_e_stage_d_controller",workspace);
kinematics = ["ned_kinematics","stage_e_reference_kinematics"];
dynamics = ["auv_dynamics","stage_e_reference_dynamics"];
thruster = ["thruster_model","stage_e_reference_thruster"];
actuator = ["mismatch_actuator","stage_e_reference_actuator"];
vehicle = ["mismatch_vehicle","stage_e_reference_vehicle"];
step = ["mismatch_step","stage_e_reference_step"];
eskf = ["stage_c_eskf","stage_e_reference_eskf"];
replay = ["stage_c_replay","stage_e_reference_replay"];
controller = ["fault_tolerant_ctrl","stage_e_reference_controller"];
integral = ["stage_e_pi","stage_e_reference_pi"];
spec = ["mismatch_spec","stage_e_reference_mismatch_spec"];
archive_alias(stageE,"stage_e_case","stage_e_reference_case",workspace,spec);
archive_alias(stageE,"simulate_case","stage_e_reference_simulate",workspace, ...
    [kinematics; dynamics; thruster; actuator; vehicle; step; replay; controller; integral]);
archive_alias(stageE,kinematics(1),kinematics(2),workspace);
archive_alias(stageE,dynamics(1),dynamics(2),workspace,kinematics);
archive_alias(stageE,thruster(1),thruster(2),workspace);
archive_alias(stageE,actuator(1),actuator(2),workspace,thruster);
archive_alias(stageE,vehicle(1),vehicle(2),workspace,[kinematics; dynamics]);
archive_alias(stageE,step(1),step(2),workspace,[actuator; vehicle]);
archive_alias(stageE,spec(1),spec(2),workspace);
archive_alias(stageE,eskf(1),eskf(2),workspace,kinematics);
archive_alias(stageE,replay(1),replay(2),workspace,eskf);
archive_alias(stageE,controller(1),controller(2),workspace,[kinematics; dynamics]);
archive_alias(stageE,"stage_e_pi","stage_e_reference_pi",workspace, ...
    ["stage_e_limit","stage_e_reference_limit"]);
archive_alias(stageE,"stage_e_limit","stage_e_reference_limit",workspace);
addpath(fullfile(root,'tests'),workspace);

fprintf('\nFull regression | MATLAB %s\n',version);
validation_suite(root);
stage_c_validation;
effort_timing_validation;
stage_d_shadow_validation;
stage_e_validation;
final_validation(root,workspace);
fprintf('PASS | Full regression suite.\n');
end

function archive_alias(commit,original,alias,workspace,calls)
if nargin<5, calls = strings(0,2); end
fixture = fullfile(fileparts(mfilename('fullpath')),'tests','fixtures','validation_sources', ...
    commit,original+".m");
assert(isfile(fixture),'AUV:RegressionArchive','Missing archived source %s.',fixture);
source = fileread(fixture);
for names = [original,alias; calls]'
    source = strrep(source,names(1)+"(",names(2)+"(");
end
destination = fullfile(workspace,alias+".m");
[file,message] = fopen(destination,'w');
assert(file~=-1,'AUV:RegressionArchive','Cannot write %s: %s',destination,message);
closeFile = onCleanup(@() fclose(file)); %#ok<NASGU>
fprintf(file,'%s',source);
end

function restore_environment(directory,matlabPath,workspace)
cd(directory);
path(matlabPath);
rmdir(workspace,'s');
end
