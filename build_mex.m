% Compiles the NMPC prediction model and its Jacobian.
% Rerun after changing manipulatorStateDT.m, manipulatorJacDT.m or myRobotFcn.m.
clear manipulatorStateDT_mex manipulatorJacDT_mex
mexArgs = {zeros(14,1), zeros(7,1), zeros(7), zeros(7), 0};
codegen manipulatorStateDT -args mexArgs -o manipulatorStateDT_mex
codegen manipulatorJacDT   -args mexArgs -o manipulatorJacDT_mex
