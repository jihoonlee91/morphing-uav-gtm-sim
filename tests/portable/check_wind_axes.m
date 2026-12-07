function check_wind_axes()
%CHECK_WIND_AXES wind_axes_coeffs, used by the analysis scripts for CD/CC/CL.

gtm_test_setup();
tol = 1e-12;

% Zero angles: wind axes = body axes.
[CD, CC, CL] = wind_axes_coeffs(0.1, -0.2, -0.9, 0, 0);
assert(abs(CD + 0.1) < tol && abs(CC - 0.2) < tol && abs(CL - 0.9) < tol, 'alpha = beta = 0');

% beta = 0: the familiar 2-D relations, and the cross-wind force is -CY.
a = [-5 0 4 12 30];
CX = [0.02 -0.01 -0.03 -0.08 0.1]; CY = [0.01 -0.02 0.03 0 0.05]; CZ = [0.3 -0.1 -0.5 -1.0 -1.2];
[CD, CC, CL] = wind_axes_coeffs(CX, CY, CZ, a, 0);
assert(max(abs(CD - (-CX.*cosd(a) - CZ.*sind(a)))) < tol, 'CD at beta = 0');
assert(max(abs(CL - (CX.*sind(a) - CZ.*cosd(a)))) < tol, 'CL at beta = 0');
assert(max(abs(CC + CY)) < tol, 'CC = -CY at beta = 0');

% A rotation keeps the magnitude of the force coefficient vector.
b = [10 -6 3 0 -20];
[CD, CC, CL] = wind_axes_coeffs(CX, CY, CZ, a, b);
assert(max(abs((CD.^2 + CC.^2 + CL.^2) - (CX.^2 + CY.^2 + CZ.^2))) < tol, 'magnitude preserved');

% Pure side force at beta: drag and cross-wind components follow the rotation.
[CD, CC, CL] = wind_axes_coeffs(0, 1, 0, 0, 30);
assert(abs(CD + sind(30)) < tol && abs(CC + cosd(30)) < tol && abs(CL) < tol, 'side force at beta = 30 deg');

% Integer-typed breakpoints (as stored in the database) are accepted.
[CD1] = wind_axes_coeffs(0.1, 0, -0.5, int16(4), int16(0));
[CD2] = wind_axes_coeffs(0.1, 0, -0.5, 4, 0);
assert(abs(CD1 - CD2) < tol, 'int16 angles');
end
