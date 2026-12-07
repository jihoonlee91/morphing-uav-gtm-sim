function [CD, CC, CL] = wind_axes_coeffs(CX, CY, CZ, alpha, beta)
%WIND_AXES_COEFFS Body-axis force coefficients to drag, cross-wind and lift coefficients.
%
%   [CD, CC, CL] = wind_axes_coeffs(CX, CY, CZ, alpha, beta)
%
%   alpha, beta in degrees; all inputs are arrays of the same size or scalars,
%   and the result is element-wise. The aerodynamic force in wind axes is
%   [-D; -C; -L] (Etkin & Reid), so with the body-to-wind rotation
%
%       CD = -( cos(a)cos(b) CX + sin(b) CY + sin(a)cos(b) CZ )
%       CC = -(-cos(a)sin(b) CX + cos(b) CY - sin(a)sin(b) CZ )
%       CL = -(-sin(a) CX               + cos(a) CZ )
%
%   At beta = 0: CD = -CX cos(a) - CZ sin(a), CC = -CY, CL = CX sin(a) - CZ cos(a).

alpha = double(alpha);
beta = double(beta);
ca = cosd(alpha); sa = sind(alpha);
cb = cosd(beta);  sb = sind(beta);

CD = -( ca.*cb.*CX + sb.*CY + sa.*cb.*CZ);
CC = -(-ca.*sb.*CX + cb.*CY - sa.*sb.*CZ);
CL = -(-sa.*CX + ca.*CZ);
end
