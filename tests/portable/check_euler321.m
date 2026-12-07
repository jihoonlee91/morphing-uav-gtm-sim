function check_euler321()
%CHECK_EULER321 euler321 builds the inertial-to-body DCM of a 3-2-1 (yaw-pitch-roll) sequence.

gtm_test_setup();
phi = 0.3; theta = -0.2; psi = 1.1;
C = euler321([phi theta psi]);

assert(norm(C*C.' - eye(3)) < 1e-12, 'DCM must be orthogonal');
assert(abs(det(C) - 1) < 1e-12, 'DCM must be a proper rotation');

Rx = [1 0 0; 0 cos(phi) sin(phi); 0 -sin(phi) cos(phi)];
Ry = [cos(theta) 0 -sin(theta); 0 1 0; sin(theta) 0 cos(theta)];
Rz = [cos(psi) sin(psi) 0; -sin(psi) cos(psi) 0; 0 0 1];
assert(norm(C - Rx*Ry*Rz) < 1e-12, 'DCM must be Rx(phi)*Ry(theta)*Rz(psi)');

% Gravity direction in body axes, as used by the accelerometer block of the model.
gb = C*[0; 0; 1];
assert(norm(gb - [-sin(theta); cos(theta)*sin(phi); cos(theta)*cos(phi)]) < 1e-12, ...
    'gravity direction in body axes');

% Row or column input gives the same result.
assert(isequal(euler321([phi; theta; psi]), C), 'input orientation must not matter');
end
