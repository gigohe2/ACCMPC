

function model = get_acc_model(varargin)
% get_acc_model([delta_t])
% States:   x = [s_ego; v_ego; a_ego]
% Input:    u = u_ego
% Params:   p = [s_oppo; v_oppo; a_oppo; R_target]
% Dynamics: sdot = v_ego
%           vdot = a_ego
%           adot = (u_ego - a_ego)/tau,  tau = 0.04

    import casadi.*

    %% system dimensions
    nx = 3;
    nu = 1;

    %% named symbolic variables (states)
    s_ego = SX.sym('s_ego');
    v_ego = SX.sym('v_ego');
    a_ego = SX.sym('a_ego');
    x     = vertcat(s_ego, v_ego, a_ego);
    xdot  = SX.sym('xdot', nx, 1);

    %% input
    u_ego = SX.sym('u_ego');

    %% stage parameters (online data)
    s_oppo   = SX.sym('s_oppo');
    v_oppo   = SX.sym('v_oppo');
    a_oppo   = SX.sym('a_oppo');
    R_target = SX.sym('R_target');
    p        = vertcat(s_oppo, v_oppo, a_oppo, R_target);

    %% dynamics (explicit & implicit)
    tau = 0.04; % time constant
    sdot_expr = v_ego;
    vdot_expr = a_ego;
    adot_expr = (u_ego - a_ego) / tau;

    f_expl_expr = vertcat(sdot_expr, vdot_expr, adot_expr);
    f_impl_expr = f_expl_expr - xdot;

    %% optional discrete-time dynamics (explicit Euler)
    if nargin > 0 && ~isempty(varargin{1})
        delta_t = varargin{1};
        disc_dyn_expr = x + delta_t * f_expl_expr;
    else
        disc_dyn_expr = [];
    end

    %% populate model
    model = AcadosModel();
    model.name         = 'acc';
    model.x            = x;
    model.xdot         = xdot;
    model.u            = u_ego;
    model.p            = p;
    model.f_expl_expr  = f_expl_expr;
    model.f_impl_expr  = f_impl_expr;
    model.disc_dyn_expr = disc_dyn_expr;
end
