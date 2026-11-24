function output = check_stability(input_json)
% Check a straight, unpowered glide with fixed controls.
data = jsondecode(input_json);
alpha = deg2rad(data.alpha_deg);
baseline = data.coefficients(:);
drag = baseline(1);
lift = baseline(3);
weight = data.mass_kg * data.gravity_m_s2;

% Use the AVL trim coefficients to balance aerodynamic force and weight
% in a steady descent. The fixed-CL AVL case speed can differ slightly.
gamma = -atan2(drag, lift);
speed = sqrt(2 * weight / (data.density_kg_m3 * data.area_m2 * hypot(lift, drag)));
aircraft = Aero.FixedWing("ReferenceArea", data.area_m2, ...
    "ReferenceLength", data.chord_m, "ReferenceSpan", data.span_m, ...
    "UnitSystem", "Metric", "AngleSystem", "Radians", "DegreesOfFreedom", "6DOF");

state = Aero.FixedWing.State("Mass", data.mass_kg, "Airspeed", speed, ...
    "Alpha", alpha, "Beta", 0, "Theta", alpha + gamma, "AngleSystem", "Radians");
state.Environment = Aero.Aircraft.Environment("Density", data.density_kg_m3, ...
    "Gravity", data.gravity_m_s2);

% The AVL mass file supplies products of inertia in aft/right/up axes.
avl_to_body = diag([-1, 1, -1]);
inertia = diag(data.inertia_diagonal_kg_m2);
products = data.products_of_inertia_kg_m2;
inertia(1,2) = -products(1); inertia(2,1) = inertia(1,2);
inertia(1,3) = -products(2); inertia(3,1) = inertia(1,3);
inertia(2,3) = -products(3); inertia(3,2) = inertia(2,3);
state.Inertia.Variables = avl_to_body * inertia * avl_to_body.';
reference = avl_to_body * data.center_of_gravity_m(:);
state.CenterOfGravity = reference.';
state.CenterOfPressure = reference.';

coefficients = Aero.FixedWing.Coefficient("ReferenceFrame", "Stability");
coefficients.StateVariables = ["Zero", "Alpha", "Beta", "P", "Q", "R"];
offset = baseline - data.angle_derivatives * [alpha; 0];
% AVL derivatives use normalized stability-axis rates. The coefficient
% object's P, Q and R entries multiply dimensional body rates in rad/s.
rate_scale = diag([data.span_m, data.chord_m, data.span_m]) / (2 * speed);
body_rate_derivatives = data.rate_derivatives * rate_scale * state.BodyToStabilityMatrix;
coefficients.Values = num2cell([offset, data.angle_derivatives, body_rate_derivatives]);
aircraft.Coefficients = coefficients;

[force, moment] = forcesAndMoments(aircraft, state, OutputReferenceFrame="Stability");
[~, derivatives] = staticStability(aircraft, state, ...
    OutputReferenceFrame="Stability", DifferentialMethod="Central");
force_scale = state.DynamicPressure * data.area_m2;
moment_scale = force_scale * [data.span_m; data.chord_m; data.span_m];
static = struct("cm_alpha", derivatives{"M", "Alpha"} / moment_scale(2), ...
    "cl_beta", derivatives{"L", "Beta"} / moment_scale(1), ...
    "cn_beta", derivatives{"N", "Beta"} / moment_scale(3));
trim_passed = norm(force) / weight <= 1e-4 && all(abs(moment) ./ moment_scale <= 1e-4);

% The rigid-body modes use U,V,W,P,Q,R,Phi,Theta. Positions and
% absolute heading are kinematic states in a straight glide.
indices = 4:11;
x = [state.BodyVelocity(:); state.P; state.Q; state.R; state.Phi; state.Theta];
A = zeros(numel(x));
for index = 1:numel(x)
    dx = zeros(size(x));
    dx(index) = 1e-5 * max(1, abs(x(index)));
    forward = dynamics_at(aircraft, state, x + dx);
    backward = dynamics_at(aircraft, state, x - dx);
    A(:, index) = (forward(indices) - backward(indices)) / (2 * dx(index));
end

poles = eig(A);
result = struct("matlab_release", version("-release"), "trim_airspeed_m_s", speed, ...
    "glide_angle_deg", rad2deg(gamma), "force_residual_n", force(:).', ...
    "moment_residual_nm", moment(:).', "trim_passed", trim_passed, ...
    "derivatives", static, "a_matrix", A, ...
    "state_order", ["U","V","W","P","Q","R","Phi","Theta"], ...
    "eigenvalues", struct("real", num2cell(real(poles)), "imag", num2cell(imag(poles))));
output = jsonencode(result);
end


function dx = dynamics_at(aircraft, state, x)
state = setBodyVelocity(state, x(1), x(2), x(3));
state.P = x(4);
state.Q = x(5);
state.R = x(6);
state.Phi = x(7);
state.Theta = x(8);
dx = nonlinearDynamics(aircraft, state);
end
