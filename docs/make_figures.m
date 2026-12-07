function make_figures(outdir)
%MAKE_FIGURES Regenerate the README figures from the aerodynamic database.
%
%   make_figures            writes docs/figures/*.png
%   make_figures(outdir)    writes them to outdir
%
%   Runs in MATLAB and in GNU Octave (no Simulink, no toolbox), e.g.
%       octave --no-gui --eval "cd docs; make_figures"
%
%   Both figures are computed from gtm_design/config/T2_polynomial_aerodatabase.mat
%   with the same code the analysis scripts use (morphing_increments.m,
%   wind_axes_coeffs.m); see gtm_design/analysis/compare_control.m.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
if nargin < 1 || isempty(outdir)
    outdir = fullfile(here, 'figures');
end
if ~exist(outdir, 'dir')
    mkdir(outdir);
end
if exist('OCTAVE_VERSION', 'builtin') && any(strcmp(available_graphics_toolkits(), 'gnuplot'))
    graphics_toolkit('gnuplot');   % renders without a display; see save_figure
end
design = fullfile(root, 'gtm_design');
addpath(fullfile(design, 'config'), fullfile(design, 'mfiles'), fullfile(design, 'analysis'));
Aero = load(fullfile(design, 'config', 'T2_polynomial_aerodatabase.mat'));
MWS = AC_baseparams_T2(struct());

control_effectiveness(Aero, MWS, fullfile(outdir, 'morphing_vs_controls.png'));
span_polars(Aero, MWS, fullfile(outdir, 'span_polars.png'));
end

% -------------------------------------------------------------------------
function control_effectiveness(Aero, MWS, file)
% Increments at beta = 0 of a 25 % wingtip retraction vs. the conventional controls.
blue = [37 125 224]/255; orange = [244 114 48]/255; aqua = [0 184 148]/255; yellow = [242 166 0]/255;

ail = Aero.dC6_ail;   rud = Aero.dC6_rud;   ele = Aero.dC3_ele;
iba = find(ail.beta == 0); ibr = find(rud.beta == 0); ibe = find(ele.beta == 0);
a_ail = double(ail.alpha); a_rud = double(rud.alpha); a_ele = double(ele.alpha);
alpha = (-5:0.5:40).';

% Aileron data are for the right aileron alone; the full +-30 deg deflection
% adds the mirrored left aileron (lateral components change sign).
dAil = squeeze(ail.data(:, iba, ail.ail == 30, :)) + ...
       squeeze(ail.data(:, iba, ail.ail == -30, :)).*repmat([1 -1 1 -1 1 -1], numel(a_ail), 1);
dRud = squeeze(rud.data(:, ibr, rud.rud == -45, :));
dEle = zeros(numel(a_ele), 6);
dEle(:, [1 3 5]) = squeeze(ele.data(:, ibe, ele.stab == 0, ele.elev == -20, :));
dMorph = zeros(numel(alpha), 6);
for k = 1:numel(alpha)
    dMorph(k, :) = morphing_increments(Aero, alpha(k), 0, 100, [0 0 0], 25, 0, MWS.b).';
end

ka = a_ail <= 40; ke = a_ele <= 40; kr = a_rud <= 40;   % plotted range
names = {'\DeltaC_X', '\DeltaC_Y', '\DeltaC_Z', '\DeltaC_l', '\DeltaC_m', '\DeltaC_n'};
f = new_figure([1300 760]);
w = 0.25; hgt = 0.30; x0 = [0.07 0.39 0.71]; y0 = [0.60 0.17];
for ii = 1:6
    ax = axes('Position', [x0(mod(ii-1, 3)+1) y0(ceil(ii/3)) w hgt]);
    hold(ax, 'on');
    h1 = plot(ax, alpha, dMorph(:, ii), '-', 'Color', blue, 'LineWidth', 2.5);
    h2 = plot(ax, a_ail(ka), dAil(ka, ii), '--', 'Color', orange, 'LineWidth', 1.5);
    h3 = plot(ax, a_ele(ke), dEle(ke, ii), '--', 'Color', aqua, 'LineWidth', 1.5);
    h4 = plot(ax, a_rud(kr), dRud(kr, ii), '--', 'Color', yellow, 'LineWidth', 1.5);
    hold(ax, 'off');
    style_axes(ax);
    xlim(ax, [-5 40]);
    xlabel(ax, 'Angle of attack (deg)');
    title(ax, [names{ii} '  (\beta = 0)']);
end
key_axes([0.2 0.005 0.65 0.085], [h1 h3 h2 h4], {'Morphing: left wingtip retracted', ...
    'Elevator -20 deg', 'Ailerons \pm30 deg', 'Rudder -45 deg'}, 2);
save_figure(f, file);
end

% -------------------------------------------------------------------------
function span_polars(Aero, MWS, file)
% Lift, drag polar and L/D of the airframe with both wingtips moved together.
% The tip data are the 25 % retraction (75 % span); the other settings scale
% that increment linearly, as the simulation does for any morphing command.
ramp = [132 185 243; 81 156 237; 37 125 224; 27 100 190; 14 61 126]/255;   % light -> dark
span = [50 75 100 125 150];
cmd = 100 - span;   % command per side: +25 = 25 % of the semi-span retracted
labels = {'50 % span (extrapolated)', '75 % span (wingtip data)', '100 % span (baseline)', ...
          '125 % span (extrapolated)', '150 % span (extrapolated)'};
styles = {'--', '-', '-', '--', '--'};

bas = Aero.C6_bas;
ib = find(bas.beta == 0);
sel = double(bas.alpha) <= 20;
alpha = double(bas.alpha(sel));
C = squeeze(bas.data(sel, ib, :));      % [CX CY CZ Cl Cm Cn]

f = new_figure([1300 470]);
ax1 = axes('Position', [0.05 0.14 0.215 0.74]);
ax2 = axes('Position', [0.315 0.14 0.215 0.74]);
ax3 = axes('Position', [0.58 0.14 0.215 0.74]);
hold(ax1, 'on'); hold(ax2, 'on'); hold(ax3, 'on');
h = zeros(1, numel(span));
for j = 1:numel(span)
    CX = C(:, 1); CZ = C(:, 3);
    for k = 1:numel(alpha)
        [dL, dR] = morphing_increments(Aero, alpha(k), 0, 100, [0 0 0], cmd(j), cmd(j), MWS.b);
        d = dL + dR;
        CX(k) = CX(k) + d(1);
        CZ(k) = CZ(k) + d(3);
    end
    [CD, ~, CL] = wind_axes_coeffs(CX, zeros(size(CX)), CZ, alpha, 0);
    width = 1.5 + (j == 3);
    plot(ax1, alpha, CL, styles{j}, 'Color', ramp(j, :), 'LineWidth', width);
    plot(ax2, CD, CL, styles{j}, 'Color', ramp(j, :), 'LineWidth', width);
    h(j) = plot(ax3, alpha, CL./CD, styles{j}, 'Color', ramp(j, :), 'LineWidth', width);
end
hold(ax1, 'off'); hold(ax2, 'off'); hold(ax3, 'off');
style_axes(ax1); style_axes(ax2); style_axes(ax3);
xlabel(ax1, 'Angle of attack (deg)'); title(ax1, 'Lift coefficient C_L');
xlabel(ax2, 'Drag coefficient C_D');  title(ax2, 'Drag polar, C_L vs C_D');
xlabel(ax3, 'Angle of attack (deg)'); title(ax3, 'Lift-to-drag ratio C_L/C_D');
key_axes([0.815 0.30 0.18 0.45], h, labels, 1);
save_figure(f, file);
end

% -------------------------------------------------------------------------
function f = new_figure(sz)
% sz = [width height] in pixels of the saved PNG.
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 sz]);
set(f, 'PaperUnits', 'inches', 'PaperPosition', [0 0 sz]/72);
end

function key_axes(pos, lines, labels, ncol)
% Legend drawn in its own axes, so that MATLAB and Octave place it identically.
ax = axes('Position', pos, 'Visible', 'off', 'XLim', [0 1], 'YLim', [0 1]);
hold(ax, 'on');
n = numel(labels);
nrow = ceil(n/ncol);
for k = 1:n
    col = floor((k-1)/nrow); row = mod(k-1, nrow);
    x = col/ncol;
    y = 1 - (row + 0.5)/nrow;
    plot(ax, x + [0.01 0.01 + 0.12/ncol], [y y], get(lines(k), 'LineStyle'), ...
        'Color', get(lines(k), 'Color'), 'LineWidth', get(lines(k), 'LineWidth'));
    text(x + 0.02 + 0.14/ncol, y, labels{k}, 'Parent', ax, 'FontSize', 11, ...
        'VerticalAlignment', 'middle', 'Color', [0.1 0.1 0.1]);
end
hold(ax, 'off');
end

function style_axes(ax)
grey = [0.35 0.35 0.35];
set(ax, 'Box', 'off', 'FontSize', 11, 'XColor', grey, 'YColor', grey, ...
    'GridColor', [0.85 0.85 0.85], 'GridAlpha', 1);
grid(ax, 'on');
end

function save_figure(f, file)
if exist('OCTAVE_VERSION', 'builtin')
    print(f, '-dpngcairo', file);   % gnuplot toolkit: PaperPosition at 72 dpi
else
    print(f, '-dpng', '-r72', file);
end
close(f);
fprintf('wrote %s\n', file);
end
