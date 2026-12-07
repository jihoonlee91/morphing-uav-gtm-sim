function root = gtm_test_setup()
%GTM_TEST_SETUP Add the non-Simulink code of the repository to the path.
%   root = gtm_test_setup() returns the repository root. Shared by the
%   portable checks (tests/portable/check_*.m), which run in MATLAB and in
%   GNU Octave because they need neither Simulink nor any toolbox.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
design = fullfile(root, 'gtm_design');
addpath(fullfile(design, 'config'), fullfile(design, 'mfiles'), fullfile(design, 'analysis'));
if exist('OCTAVE_VERSION', 'builtin')
    % init_design loads the aero database by name from the path, as in MATLAB.
    warning('off', 'Octave:data-file-in-path');
end
end
