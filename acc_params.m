%% ACC parameters
R_target = 40.0;

%% MPC parameters
N = 60; % Number of horizon
dt = 0.05; % sampling step for each horizon
Tf = N*dt; % total time step 

% constraints 
U_max = 10; % maximum input u

% cost weights
q_s = 500.0; % station penalty
q_v = 50.0; 
q_a = 10.0;
r_u = 500.0;