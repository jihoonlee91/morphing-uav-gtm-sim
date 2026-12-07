function check_units()
%CHECK_UNITS Unit conventions and conversion constants of the m-files.
%   The simulation works in US customary units: ft, ft/s, slug, lbf, slug*ft^2,
%   airspeeds in knots, angles in radians inside the state vector and in degrees
%   in the trim/IC interfaces. This check pins those conventions down.

gtm_test_setup();
kt = 1852/3600/0.3048;   % exact ft/s per knot (1 kt = 1852 m/h, 1 ft = 0.3048 m)

% init_design.m and seteomic.m convert with fps2knots = 0.592487 and linmodel.m
% with 1.6878 ft/s per knot: both exact to their 6 significant digits (5e-6).
fps2knots = 0.592487;
assert(abs(1/fps2knots - kt)/kt < 1e-5, 'knot conversion constant of init_design/seteomic is off');
assert(abs(1.6878 - kt)/kt < 1e-5, 'knot conversion constant of linmodel is off');

% The Simulink rate normalisation (hykal blending, forced-oscillation blocks and
% morphing_increments.m) uses 1.689 ft/s per knot: 0.07 % off, a known
% approximation inherited from NASA GTM_DesignSim.
assert(abs(1.689 - kt)/kt < 1e-3, 'rate normalisation knot constant is off by more than 0.1 %');

% Default initial condition of init_design: 75 kt, alpha 3 deg, gamma 1 deg,
% wings level, heading east, 800 ft, Wallops (37.827926944 N, 75.494061666 W).
MWS = init_design('GTM_T2');
x = MWS.StatesInp;
assert(numel(x) == 12, 'StatesInp must hold the 12 EOM states');
assert(abs(norm(x(1:3))/kt - 75) < 1e-3, 'initial airspeed: body velocities must be in ft/s');
assert(abs(atan2(x(3), x(1))*180/pi - 3) < 1e-9, 'initial alpha');
assert(abs(x(11)*180/pi - 4) < 1e-9, 'theta must equal alpha + gamma, in radians');
assert(abs(x(12) - pi/2) < 1e-12, 'initial heading east, in radians');
assert(abs(x(7)*180/pi - 37.827926944) < 1e-9 && abs(x(8)*180/pi + 75.494061666) < 1e-9, ...
    'latitude/longitude must be in radians');
assert(x(9) == 800, 'altitude in ft');
assert(abs(MWS.Timestep - 1/200) < eps, 'simulation step 1/200 s');

% Mass properties: weight in lbf, inertia in slug*ft^2 with the sign convention
% of the "Form Inertia Matrix" block, I = [Ixx -Ixy -Ixz; -Ixy Iyy -Iyz; -Ixz -Iyz Izz].
g = 32.17405;   % ft/s^2, used by the model to turn weight into mass
m = MWS.w0/g;
assert(abs(m - 57.75/32.17405) < 1e-12, 'mass from gross weight');
I0 = MWS.Inertia0;   % [Ixx Iyy Izz Ixz Iyz Ixy]
I = [I0(1) -I0(6) -I0(4); -I0(6) I0(2) -I0(5); -I0(4) -I0(5) I0(3)];
assert(all(eig(I) > 0), 'inertia tensor must be positive definite');
assert(I0(1) + I0(2) >= I0(3) && I0(2) + I0(3) >= I0(1) && I0(3) + I0(1) >= I0(2), ...
    'principal moments must satisfy the triangle inequalities');

% Geometry in ft: the CG and reference point sit on the mean aerodynamic chord,
% the engines symmetric about the centre line.
assert(MWS.S > 0 && MWS.b > 0 && MWS.Cbar > 0, 'reference geometry');
assert(abs(MWS.b^2/MWS.S - 7.948) < 1e-3, 'aspect ratio b^2/S of the T2 reference wing');
assert(abs(MWS.engl_pos(2) + MWS.engr_pos(2)) < 1e-12, 'engines symmetric in y');
end
