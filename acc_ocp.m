%% ACC OCP (acados MATLAB)
% clc, clear, close all
import casadi.*
simulink_opts = get_acados_simulink_opts;


% --- initialize vehicle state
run('acc_init.m');
% --- initial state 
x0 = [s0_ego; v0_ego; a0_ego];  % [3x1]

% --- initialize parameters
run('acc_params.m');

% --- model ---
model = get_acc_model();        % name='acc', x=[s;v;a], u=[u], p=[s_o; v_o; a_o; R_t]

% --- OCP object ---
ocp = AcadosOcp();
ocp.model = model;


% ---------- COST: NONLINEAR_LS ----------
s_ego = model.x(1);  v_ego = model.x(2); a_ego = model.x(3);
s_oppo = model.p(1); v_oppo = model.p(2); a_oppo = model.p(3);
e_s = ((s_oppo - s_ego) - model.p(4));
e_v = v_oppo - v_ego;
e_a = a_oppo - a_ego;
u   = model.u;

% stage / terminal outputs
ocp.model.cost_y_expr   = vertcat(e_s, e_v, e_a, u);
ocp.model.cost_y_expr_e = vertcat(e_s, e_v, e_a);

% weights (Python: q_s, q_v, q_a, r_u)
W   = diag([q_s, q_v, q_a, r_u]);
W_e = diag([q_s, q_v, q_a]);

ocp.cost.cost_type   = 'NONLINEAR_LS';
ocp.cost.cost_type_e = 'NONLINEAR_LS';
ocp.cost.W   = W;
ocp.cost.W_e = W_e;
ocp.cost.yref   = zeros(4,1);
ocp.cost.yref_e = zeros(3,1);

% ---------- CONSTRAINTS ----------
% 1) input bounds: u in [-U_max, U_max]
ocp.constraints.idxbu = 0;                 % u_ego
ocp.constraints.lbu   = -U_max;
ocp.constraints.ubu   =  U_max;

% 2) state bound: v_ego >= 0
ocp.constraints.idxbx = 1;                 % v_ego
ocp.constraints.lbx   = 0.0;
ocp.constraints.ubx   = 1e9;

% % 3) lower bound of e_s
% ocp.model.con_h_expr = e_s;     % (dim: 1)
% ocp.constraints.lh   = -10.0;
% ocp.constraints.uh   = 1e9;    
% 



% initial state
ocp.constraints.x0 = x0;

% default parameters
ocp.parameter_values = zeros(4,1);

% ---------- SOLVER OPTIONS ----------
ocp.solver_options.N_horizon        = N;
ocp.solver_options.tf               = Tf;
ocp.solver_options.qp_solver        = 'PARTIAL_CONDENSING_HPIPM';
ocp.solver_options.hessian_approx   = 'GAUSS_NEWTON';
ocp.solver_options.integrator_type  = 'ERK';
ocp.solver_options.nlp_solver_type  = 'SQP_RTI';
ocp.solver_options.qp_solver_cond_N = N;
ocp.solver_options.qp_solver_warm_start = 1; %warm start primal variables
ocp.solver_options.print_level      = 0;

ocp.simulink_opts = simulink_opts;

% ---------- CREATE SOLVER ----------
ocp_solver = AcadosOcpSolver(ocp);

%%

% ---------- (선택) 초기 추정치 ----------
nx = length(model.x); nu = length(model.u);
ocp_solver.set('constr_x0', x0);
ocp_solver.set('init_x', zeros(nx, N+1));
ocp_solver.set('init_u', zeros(nu, N));
ocp_solver.set('init_pi', zeros(nx, N));   % multipliers




%% Sfunction for Simulink simulation
cd c_generated_code

make_sfun; % ocp solver
make_sfun_sim; % integrator

%% Run simulink
nx = length(model.x);
nu = length(model.u);
np = length(model.p);

ny_0 = nu;
ny = nx + nu;
ny_e = nx;


