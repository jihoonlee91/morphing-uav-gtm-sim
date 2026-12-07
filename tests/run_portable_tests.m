function run_portable_tests()
%RUN_PORTABLE_TESTS Run the checks in tests/portable without the MATLAB test framework.
%   Works in GNU Octave and in MATLAB, so the parts of the repository that do
%   not need Simulink can be tested anywhere:
%
%       octave --no-gui --eval "run_portable_tests" (from the tests folder)
%
%   In MATLAB the same checks also run inside runtests("tests") via PortableTest.m.

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'portable'));
files = dir(fullfile(here, 'portable', 'check_*.m'));
if isempty(files)
    error('run_portable_tests:noChecks', 'No checks found in %s', fullfile(here, 'portable'));
end

nfail = 0;
for k = 1:numel(files)
    name = files(k).name(1:end-2);
    t0 = tic;
    try
        feval(name);
        fprintf('PASS  %-32s (%.1f s)\n', name, toc(t0));
    catch err
        nfail = nfail + 1;
        fprintf('FAIL  %-32s\n      %s\n', name, err.message);
    end
end
fprintf('%d of %d checks passed\n', numel(files) - nfail, numel(files));
if nfail > 0
    error('run_portable_tests:failed', '%d of %d checks failed', nfail, numel(files));
end
end
