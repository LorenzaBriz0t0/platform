function output = check_stability(input_json)
% Check a straight, unpowered glide with fixed controls.
data = jsondecode(input_json);
alpha = deg2rad(data.alpha_deg);
baseline = data.coefficients(:);
weight = data.mass_kg * data.gravity_m_s2;

% Validate the same airspeed and attitude that AVL used for glide trim.
speed = data.avl_airspeed_m_s;
theta = deg2rad(data.pitch_deg);
gamma = theta - alpha;
aircraft = Aero.FixedWing("ReferenceArea", data.area_m2, ...
    "ReferenceLength", data.chord_m, "ReferenceSpan", data.span_m, ...
    "UnitSystem", "Metric", "AngleSystem", "Radians", "DegreesOfFreedom", "6DOF");

state = Aero.FixedWing.State("Mass", data.mass_kg, "Airspeed", speed, ...
    "Alpha", alpha, "Beta", 0, "Theta", theta, "AngleSystem", "Radians");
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
rigid_inertia = state.Inertia.Variables;
apparent_mass = avl_to_body * data.apparent_mass_matrix_kg * avl_to_body.';
apparent_inertia = avl_to_body * data.apparent_inertia_matrix_kg_m2 * avl_to_body.';
effective_mass = data.mass_kg * eye(3) + apparent_mass;
effective_inertia = rigid_inertia + apparent_inertia;
reference = avl_to_body * data.center_of_gravity_m(:);
state.CenterOfGravity = reference.';
state.CenterOfPressure = reference.';

coefficients = Aero.FixedWing.Coefficient("ReferenceFrame", "Stability");
coefficients.StateVariables = ["Zero", "Alpha", "Beta", "P", "Q", "R"];
% AVL 3.52 ST omits CDREF from CYb, although MODE includes it.
angle_derivatives = data.angle_derivatives;
angle_derivatives(2,2) = angle_derivatives(2,2) - data.profile_drag_coefficient;
offset = baseline - angle_derivatives * [alpha; 0];
% AVL derivatives use normalized stability-axis rates. The coefficient
% object's P, Q and R entries multiply dimensional body rates in rad/s.
rate_scale = diag([data.span_m, data.chord_m, data.span_m]) / (2 * speed);
body_rate_derivatives = data.rate_derivatives * rate_scale * state.BodyToStabilityMatrix;
coefficients.Values = num2cell([offset, angle_derivatives, body_rate_derivatives]);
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
    forward = dynamics_at(aircraft, state, x + dx, effective_mass, effective_inertia);
    backward = dynamics_at(aircraft, state, x - dx, effective_mass, effective_inertia);
    A(:, index) = (forward(indices) - backward(indices)) / (2 * dx(index));
end

poles = eig(A);
result = struct("dynamics_model", "avl-3.52-apparent-mass", ...
    "apparent_mass_matrix_body_kg", apparent_mass, ...
    "apparent_inertia_matrix_body_kg_m2", apparent_inertia, ...
    "effective_cy_beta", angle_derivatives(2,2), ...
    "matlab_release", version("-release"), "trim_airspeed_m_s", speed, ...
    "glide_angle_deg", rad2deg(gamma), "force_residual_n", force(:).', ...
    "moment_residual_nm", moment(:).', "trim_passed", trim_passed, ...
    "derivatives", static, "a_matrix", A, ...
    "state_order", ["U","V","W","P","Q","R","Phi","Theta"], ...
    "eigenvalues", struct("real", num2cell(real(poles)), "imag", num2cell(imag(poles))));
output = jsonencode(result);
end


function dx = dynamics_at(aircraft, state, x, effective_mass, effective_inertia)
state = setBodyVelocity(state, x(1), x(2), x(3));
state.P = x(4);
state.Q = x(5);
state.R = x(6);
state.Phi = x(7);
state.Theta = x(8);
dx = nonlinearDynamics(aircraft, state);
% Match AVL SYSMAT: gravity is an acceleration outside the effective-mass
% inverse. Keep the physical mass for the independent force/trim check.
velocity = x(1:3);
omega = x(4:6);
gravity = state.Environment.Gravity * [-sin(x(8)); sin(x(7))*cos(x(8)); cos(x(7))*cos(x(8))];
force = state.Mass * (dx(4:6) - gravity + cross(omega, velocity));
inertia = state.Inertia.Variables;
moment = inertia * dx(7:9) + cross(omega, inertia * omega);
dx(4:6) = effective_mass \ (force - cross(omega, effective_mass * velocity)) + gravity;
dx(7:9) = effective_inertia \ (moment - cross(omega, effective_inertia * omega));
end
