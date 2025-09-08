clear all; clc;

run('C:\acados\examples\acados_matlab_octave\acados_env_variables_windows.m')

simulink_opts = get_acados_simulink_opts;
acc_ocp;
% acc_ocp_2;
