function check_aero_database()
%CHECK_AERO_DATABASE Integrity of the GTM-T2 aerodynamic database the model loads.

root = gtm_test_setup();
A = load(fullfile(root, 'gtm_design', 'config', 'T2_polynomial_aerodatabase.mat'));

% Breakpoints strictly increasing and table sizes consistent with them.
check_grid(A.C6_bas.data, {A.C6_bas.alpha, A.C6_bas.beta}, 6, 'C6_bas');
check_grid(A.dC6_ail.data, {A.dC6_ail.alpha, A.dC6_ail.beta, A.dC6_ail.ail}, 6, 'dC6_ail');
check_grid(A.dC6_rud.data, {A.dC6_rud.alpha, A.dC6_rud.beta, A.dC6_rud.rud}, 6, 'dC6_rud');
check_grid(A.dC3_p.data, {A.dC3_p.alpha, A.dC3_p.phat}, 3, 'dC3_p');
check_grid(A.dC3_q.data, {A.dC3_q.alpha, A.dC3_q.qhat}, 3, 'dC3_q');
check_grid(A.dC3_r.data, {A.dC3_r.alpha, A.dC3_r.rhat}, 3, 'dC3_r');
bas = A.dC6_damage.bas;
check_grid(bas.data, {bas.alpha, bas.beta, 1:6}, 6, 'dC6_damage.bas');
dds = A.dC6_damage.ddscale;
check_grid(dds.data, {dds.alpha, 1:6, 1:3}, 6, 'dC6_damage.ddscale');

% The undamaged airframe is laterally symmetric: CY, Cl and Cn are odd in beta.
assert(isequal(double(A.C6_bas.beta(:)), -flipud(double(A.C6_bas.beta(:)))), 'beta grid symmetric about 0');
lat = A.C6_bas.data(:, :, [2 4 6]);
assert(max(abs(reshape(lat + lat(:, end:-1:1, :), [], 1))) < 1e-12, 'CY, Cl, Cn must be odd in beta');

% Damage case 4 (the morphing data, 25 % of the left wingtip removed) loses
% lift and rolls left at moderate alpha.
ib = find(bas.beta == 0);
ia = find(bas.alpha >= 2 & bas.alpha <= 12);
assert(all(bas.data(ia, ib, 4, 3) > 0), 'case 4: dCZ > 0 (lift loss)');
assert(all(bas.data(ia, ib, 4, 4) < 0), 'case 4: dCl < 0 (left wing down)');

% Roll-damping scale factors of case 4 lie in (0, 1] at low alpha: the tip
% loss reduces |Cl_p| and changes nothing else.
s = squeeze(dds.data(dds.alpha <= 20, 4, 1, :));
assert(all(s(:, 4) > 0 & s(:, 4) < 1), 'case 4 scales roll damping down');
assert(all(all(s(:, [1 2 3 5 6]) == 1)), 'case 4 roll-rate scaling only affects Cl at low alpha');
end

function check_grid(data, grids, ncoef, name)
assert(all(isfinite(data(:))), [name ': non-finite entries']);
sz = size(data);
for k = 1:numel(grids)
    g = double(grids{k}(:));
    assert(all(diff(g) > 0), sprintf('%s: breakpoints of dimension %d not increasing', name, k));
    assert(sz(k) == numel(g), sprintf('%s: dimension %d has %d entries, %d breakpoints', name, k, sz(k), numel(g)));
end
assert(sz(end) == ncoef, sprintf('%s: last dimension must hold %d coefficients', name, ncoef));
end
