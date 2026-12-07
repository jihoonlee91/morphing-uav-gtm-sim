function [dC6_left, dC6_right] = morphing_increments(Aero, alpha, beta, tas, pqr, AILL, AILR, B)
%MORPHING_INCREMENTS Wingtip-morphing aerodynamic increments (reference implementation).
%
%   [dC6_left, dC6_right] = morphing_increments(Aero, alpha, beta, tas, pqr, AILL, AILR, B)
%
%   Plain MATLAB/Octave version of the Simulink subsystem
%       gtm_design/GTM_T2/Aero/Control Surfaces/Ailerons
%   in which the left and right aileron channels are repurposed as wingtip-morphing
%   commands. It needs no Simulink, so it documents the model, runs under GNU Octave,
%   and is the reference that tests/MorphingAeroTest.m checks the Simulink block against.
%
%   Inputs
%     Aero         aerodynamic database, i.e. load('T2_polynomial_aerodatabase')
%     alpha, beta  angle of attack and sideslip (deg)
%     tas          true airspeed (knots)
%     pqr          body angular rates [p q r] (rad/s)
%     AILL, AILR   morphing commands on the left/right aileron channels, limited to
%                  +-25 by the servo models. +25 = wingtip retracted by the NASA
%                  "left wingtip off" amount (about 25 % of the semi-span),
%                  -25 = extended by the same amount (see "Model" below)
%     B            wing span (ft), MWS.b
%
%   Outputs
%     dC6_left, dC6_right   6x1 coefficient increments [CX CY CZ Cl Cm Cn]
%                           (body axes, about the reference CG) of the left/right side
%
%   Model
%     The increment of one side is NASA damage case 4 of the GTM-T2 database
%     ("left wingtip off", loss of about 25 % of the left semi-span), scaled
%     linearly by command/25:
%       - static part:  Aero.dC6_damage.bas.data(alpha, beta, case 4, :)
%       - roll-damping part: (ddscale(alpha, case 4, p, :) - 1) .* dC3_p(alpha, phat)
%         with phat = p*B/(2*V) and V = 1.689*tas, as in the Simulink block.
%     Commands between -25 and 0 are therefore a linear extrapolation of the
%     tip-removal data, not measured extension data.
%     The right side is the mirror image of the left side: beta, p and r change sign
%     before the table look-ups, and the lateral components (CY, Cl, Cn) change sign
%     afterwards.
%     Table look-ups interpolate linearly and hold the end values outside the
%     breakpoints, like the Simulink look-up blocks (linear prelookup + clipping).

kts2fps = 1.689;   % knots -> ft/s, the value used by the Simulink normalisation blocks
damage_case = 4;   % NASA GTM-T2 damage case 4: left wingtip off (~25 % semi-span)
mirror = [1; -1; 1; -1; 1; -1];

V = 2*kts2fps*min(max(tas, 1), 10000);   % 2*V in ft/s, TAS saturated as in Simulink
pqr = pqr(:);
phat = pqr(1)*B/V;

left  = side_increment(Aero, alpha,  beta,  phat, damage_case);
right = side_increment(Aero, alpha, -beta, -phat, damage_case);

dC6_left  = left*(AILL/25);
dC6_right = mirror.*right*(AILR/25);
end

function d = side_increment(Aero, alpha, beta, phat, damage_case)
% Left-side increment of damage case `damage_case` (6x1).
bas = Aero.dC6_damage.bas;
d = zeros(6,1);
for k = 1:6
    d(k) = interp2_clip(double(bas.alpha), double(bas.beta), bas.data(:,:,damage_case,k), alpha, beta);
end

% Roll-damping increment: (scale - 1) times the undamaged forced-oscillation term.
scale = zeros(6,1);
dds = Aero.dC6_damage.ddscale;
for k = 1:6
    scale(k) = interp1_clip(double(dds.alpha), dds.data(:,damage_case,1,k), alpha);
end
fo = zeros(6,1);
P = Aero.dC3_p;   % outputs [dCY dCl dCn]
for k = 1:3
    fo(2*k) = interp2_clip(double(P.alpha), double(P.phat), P.data(:,:,k), alpha, phat);
end
d = d + (scale - 1).*fo;
end

function v = interp1_clip(x, y, xi)
xi = min(max(xi, x(1)), x(end));
v = interp1(x(:), y(:), xi, 'linear');
end

function v = interp2_clip(x, y, Z, xi, yi)
% Z is indexed Z(ix, iy) with breakpoints x (rows) and y (columns).
xi = min(max(xi, x(1)), x(end));
yi = min(max(yi, y(1)), y(end));
v = interpn(x(:), y(:), Z, xi, yi, 'linear');
end
