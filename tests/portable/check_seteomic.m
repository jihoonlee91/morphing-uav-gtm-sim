function check_seteomic()
%CHECK_SETEOMIC seteomic sets named initial conditions in the right units.
%   Includes the regression check for the beta bug: when only some of
%   tas/alpha/beta were given, seteomic recovered the current sideslip with
%   cos(alpha) of an angle in degrees, so beta changed sign for typical alpha.

gtm_test_setup();
MWS = init_design('GTM_T2');

M = seteomic(MWS, 'tas', 90, 'alpha', 4, 'beta', 5);
[tas, alpha, beta] = airdata(M.StatesInp(1:3));
assert(abs(tas - 90) < 1e-9 && abs(alpha - 4) < 1e-9 && abs(beta - 5) < 1e-9, ...
    'tas/alpha/beta given together');

% Changing one of the coupled values keeps the other two.
M2 = seteomic(M, 'tas', 110);
[tas, alpha, beta] = airdata(M2.StatesInp(1:3));
assert(abs(tas - 110) < 1e-9, 'tas');
assert(abs(alpha - 4) < 1e-9, 'alpha must be kept when only tas is set');
assert(abs(beta - 5) < 1e-9, sprintf('beta must be kept when only tas is set (got %.4f deg)', beta));

M3 = seteomic(M, 'alpha', 8);
[tas, alpha, beta] = airdata(M3.StatesInp(1:3));
assert(abs(tas - 90) < 1e-9 && abs(alpha - 8) < 1e-9 && abs(beta - 5) < 1e-9, ...
    'tas and beta must be kept when only alpha is set');

M4 = seteomic(M, 'beta', -3);
[tas, alpha, beta] = airdata(M4.StatesInp(1:3));
assert(abs(tas - 90) < 1e-9 && abs(alpha - 4) < 1e-9 && abs(beta + 3) < 1e-9, ...
    'tas and alpha must be kept when only beta is set');

% Rates and angles are given in degrees and stored in radians; altitude in ft.
M5 = seteomic(MWS, 'p', 10, 'q', -5, 'r', 2, 'phi', 30, 'theta', 5, 'psi', 270, ...
    'alt', 1500, 'lat', 37.1, 'lon', -76.2);
d2r = pi/180;
expected = [10 -5 2 37.1 -76.2]*d2r;
assert(norm(M5.StatesInp([4 5 6 7 8]).' - expected) < 1e-12, 'rates and lat/lon in radians');
assert(norm(M5.StatesInp(10:12).' - [30 5 270]*d2r) < 1e-12, 'Euler angles in radians');
assert(M5.StatesInp(9) == 1500, 'altitude in ft');
assert(isequal(M5.StatesInp(1:3), MWS.StatesInp(1:3)), 'velocities untouched when not given');

% Unknown names are rejected.
failed = false;
try
    seteomic(MWS, 'airspeed', 80);
catch err
    failed = ~isempty(strfind(err.message, 'Unknown name'));
end
assert(failed, 'unknown names must raise an error');
end

function [tas, alpha, beta] = airdata(V)
fps2knots = 0.592487;
tas = norm(V)*fps2knots;
alpha = atan2(V(3), V(1))*180/pi;
beta = asin(V(2)/norm(V))*180/pi;
end
