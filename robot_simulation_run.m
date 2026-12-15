clear
clc

% Load Java once. Otherwise desktop MATLAB searches for it again on every NMPC
% step (about 0.4 s each time), which makes the simulation many times slower.
try
    java.lang.System.getProperty('java.version');
catch
    warning('Java could not be loaded, so the simulation may run slowly.')
end

load robot_tree.mat
robot_parameters

% compile the NMPC model if the MEX files are missing or out of date
mexInfo = [dir(['manipulatorStateDT_mex.' mexext]); dir(['manipulatorJacDT_mex.' mexext])];
srcInfo = [dir('manipulatorStateDT.m'); dir('manipulatorJacDT.m'); dir('myRobotFcn.m')];
if numel(mexInfo) < 2 || max([srcInfo.datenum]) > min([mexInfo.datenum])
    disp('Compiling the NMPC model, this takes a few minutes...')
    build_mex
end

open robot_simulation.slx
controller
