%% Unified Simulation Launch Script
% Initializes the MATLAB path, system parameters, robot model, MEX files,
% NMPC controller, and opens the integrated Simulink model.

clear
clc

% Add utilities (robot and ball helper functions) to the MATLAB path
projectRoot   = fileparts(mfilename('fullpath'));
utilitiesDir  = fullfile(projectRoot, 'utilities');
robotUtilsDir = fullfile(utilitiesDir, 'robot');
addpath(genpath(utilitiesDir));

% Load Java once. Otherwise desktop MATLAB searches for it again on every NMPC
% step (about 0.4 s each time), which makes the simulation many times slower.
try
    java.lang.System.getProperty('java.version');
catch
    warning('Java could not be loaded, so the simulation may run slowly.');
end

% Load unified system parameters (robot + ball) and robot rigidBodyTree
system_parameters

% Open integrated Simulink model and configure the NMPC controller
open_system(fullfile(projectRoot, 'JohnyAndBall.slx'));

% Compile the NMPC/UKF prediction model if MEX files are missing or out of date
mexInfo = [ ...
    dir(fullfile(robotUtilsDir, ['manipulatorStateDT_mex.' mexext])); ...
    dir(fullfile(robotUtilsDir, ['manipulatorJacDT_mex.' mexext]))];
srcInfo = [ ...
    dir(fullfile(robotUtilsDir, 'manipulatorStateDT.m')); ...
    dir(fullfile(robotUtilsDir, 'manipulatorJacDT.m')); ...
    dir(fullfile(robotUtilsDir, 'myRobotFcn.m')); ...
    dir(fullfile(projectRoot,   'robot_tree.mat')); ...
    dir(fullfile(projectRoot,   'controller.m'))];

if numel(mexInfo) < 2 || max([srcInfo.datenum]) > min([mexInfo.datenum])
    disp('MEX files are missing or out of date. Running rebuild_mex...');
    rebuild_mex
else
    controller
end
