%% Rebuild MEX Files
% Run this script whenever the robot dynamic model or controller changes
% (e.g., robot_tree.mat, myRobotFcn.m, manipulatorStateDT.m, manipulatorJacDT.m,
% or controller.m) to regenerate the compiled MEX files.

projectRoot   = fileparts(mfilename('fullpath'));
utilitiesDir  = fullfile(projectRoot, 'utilities');
robotUtilsDir = fullfile(utilitiesDir, 'robot');

addpath(genpath(utilitiesDir));

% Unload existing MEX files before recompiling
clear manipulatorStateDT_mex manipulatorJacDT_mex

% Regenerate myRobotFcn.m if robot_tree.mat was updated or myRobotFcn.m is missing
robotTreeMat = fullfile(projectRoot, 'robot_tree.mat');
robotFcnFile = fullfile(robotUtilsDir, 'myRobotFcn.m');
if exist(robotTreeMat, 'file')
    matInfo = dir(robotTreeMat);
    fcnInfo = dir(robotFcnFile);
    if isempty(fcnInfo) || matInfo.datenum > fcnInfo.datenum
        disp('Regenerating utilities/robot/myRobotFcn.m from robot_tree.mat...');
        tmpRobotData = load(robotTreeMat, 'robot');
        prevDir = pwd;
        cleanupDir = onCleanup(@() cd(prevDir));
        cd(robotUtilsDir);
        writeAsFunction(tmpRobotData.robot, 'myRobotFcn');
        clear cleanupDir tmpRobotData prevDir
        rehash
    end
end

% Compile the discrete NMPC/UKF prediction model and its Jacobian
disp('Compiling manipulatorStateDT_mex and manipulatorJacDT_mex (this may take a few minutes)...');
mexArgs = {zeros(14,1), zeros(7,1), zeros(7), zeros(7), 0};

codegen('manipulatorStateDT', '-args', mexArgs, '-o', fullfile(robotUtilsDir, 'manipulatorStateDT_mex'));
codegen('manipulatorJacDT',   '-args', mexArgs, '-o', fullfile(robotUtilsDir, 'manipulatorJacDT_mex'));

rehash
disp('MEX rebuild complete.');

% If the integrated simulation is already loaded and workspace parameters exist,
% refresh the NMPC controller object and parameter bus.
if bdIsLoaded('JohnyAndBall') && exist('robot', 'var') && exist('ts_controller', 'var')
    disp('Refreshing NMPC controller configuration...');
    controller
end
