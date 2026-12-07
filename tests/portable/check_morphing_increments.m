function check_morphing_increments()
%CHECK_MORPHING_INCREMENTS Physical properties of the wingtip-morphing aero increments.
%   Checks morphing_increments.m, the reference for the Simulink block
%   gtm_design/GTM_T2/Aero/Control Surfaces/Ailerons (tests/MorphingAeroTest.m
%   compares the two in MATLAB).

root = gtm_test_setup();
Aero = load(fullfile(root, 'gtm_design', 'config', 'T2_polynomial_aerodatabase.mat'));
MWS = AC_baseparams_T2(struct());
B = MWS.b;
M = [1; -1; 1; -1; 1; -1];   % mirror image: lateral components change sign
tol = 1e-12;

% No command, no increment.
[L, R] = morphing_increments(Aero, 6, 3, 100, [0.2 0.1 -0.1], 0, 0, B);
assert(all(L == 0) && all(R == 0), 'zero command must give zero increment');

% +25 on the left at a breakpoint without rates reproduces NASA damage case 4
% ("25 % of the left wingtip removed") exactly.
[L, R] = morphing_increments(Aero, 4, 0, 100, [0 0 0], 25, 0, B);
ia = find(Aero.dC6_damage.bas.alpha == 4);
ib = find(Aero.dC6_damage.bas.beta == 0);
assert(norm(L - squeeze(Aero.dC6_damage.bas.data(ia, ib, 4, :))) < tol, 'left +25 = damage case 4');
assert(all(R == 0), 'right side idle');

% Removing the left tip costs lift and rolls the aircraft left (Cl < 0).
assert(L(3) > 0 && L(4) < 0, 'left tip retraction: less lift (dCZ > 0), left wing down (dCl < 0)');

% Linear in the command; negative commands are the linear extrapolation.
[L1, R1] = morphing_increments(Aero, 7, -4, 90, [0.3 -0.05 0.1], 10, -15, B);
[L2, R2] = morphing_increments(Aero, 7, -4, 90, [0.3 -0.05 0.1], 20, -30, B);
assert(norm(L2 - 2*L1) < tol && norm(R2 - 2*R1) < tol, 'increments must be linear in the command');

% Mirror symmetry: swapping the commands and mirroring the flight state
% (beta, p, r change sign) mirrors the total increment.
states = [ 4  0   0    0    0;     % alpha beta p q r (deg, deg, rad/s)
           6  5   0.4  0.1 -0.2;
          10 -7  -0.6  0.0  0.3;
          -2  2   0.2 -0.2  0.0];
cmds = [25 0; 0 25; 10 -15; -20 20; 25 25];
for i = 1:size(states, 1)
    s = states(i, :);
    for j = 1:size(cmds, 1)
        c = cmds(j, :);
        [L, R] = morphing_increments(Aero, s(1), s(2), 100, s(3:5), c(1), c(2), B);
        [Lm, Rm] = morphing_increments(Aero, s(1), -s(2), 100, [-s(3) s(4) -s(5)], c(2), c(1), B);
        assert(norm((L + R) - M.*(Lm + Rm)) < tol, ...
            sprintf('mirror symmetry violated at state %d, command [%g %g]', i, c(1), c(2)));
    end
end

% Symmetric morphing in symmetric flight has no lateral increment.
[L, R] = morphing_increments(Aero, 5, 0, 100, [0 0.2 0], 15, 15, B);
assert(norm(L([2 4 6]) + R([2 4 6])) < tol, 'symmetric morphing must not produce lateral forces/moments');

% Retracting both tips reduces roll damping: in a positive roll the morphing
% increment adds a positive rolling moment, twice the one-side value.
p = 0.5;
[L, R] = morphing_increments(Aero, 4, 0, 100, [p 0 0], 25, 25, B);
[L0, R0] = morphing_increments(Aero, 4, 0, 100, [0 0 0], 25, 25, B);
dyn = (L + R) - (L0 + R0);
dynL = L - L0;
assert(dyn(4) > 0, 'tip retraction must reduce roll damping');
assert(abs(dyn(4) - 2*dynL(4)) < tol, 'both tips must contribute equally');
% Only the rolling moment (and, above 30 deg alpha, the yawing moment) changes.
assert(norm(dyn([1 2 3 5 6])) < tol, 'roll-rate increment must only change Cl at low alpha');

% A pitch rate alone does not change the morphing increments.
[Lq, Rq] = morphing_increments(Aero, 4, 0, 100, [0 0.3 0], 25, -25, B);
[L0, R0] = morphing_increments(Aero, 4, 0, 100, [0 0 0], 25, -25, B);
assert(norm((Lq + Rq) - (L0 + R0)) < tol, 'pitch rate must not change the morphing increments');
end
