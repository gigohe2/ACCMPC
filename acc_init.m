%% initialize vehicle state and parameters


% vehicle parameters
m = 778.81;
Iz = 1652.0;
Cf = 59105.18;
Cr = 93070.06;
L = 2.9718;
lf = L * 0.58;
lr = L * 0.42;
tau = 0.1;

% initial state
x0_ego = 0;
y0_ego = 0;
s0_ego = x0_ego;
v0_ego = 30.0;
a0_ego = 0.0;

x0 = [x0_ego; v0_ego; a0_ego];

x0_oppo = 100.0;
y0_oppo = 0;
s0_oppo = x0_oppo;
v0_oppo = 10.0;
a0_oppo = 0.0;



% acceleration profile (s - a format)
LUT_data = readtable('s_acceleration_profile_smoothed.csv');

LUT_acceleration_s = LUT_data.s;
LUT_acceleration_a = LUT_data.acceleration_smoothed;




