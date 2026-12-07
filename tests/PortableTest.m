classdef PortableTest < matlab.unittest.TestCase
    % Runs the Simulink-free checks in tests/portable inside the MATLAB test
    % framework. The same checks run in GNU Octave through
    % tests/run_portable_tests.m, so every check_*.m file is picked up here
    % automatically.

    properties (TestParameter)
        check
    end

    methods (TestParameterDefinition, Static)
        function check = findChecks()
            files = dir(fullfile(fileparts(mfilename("fullpath")), "portable", "check_*.m"));
            check = cellfun(@(n) n(1:end-2), {files.name}, "UniformOutput", false);
        end
    end

    methods (TestClassSetup)
        function addPortableFolder(tc)
            tc.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(fileparts(mfilename("fullpath")), "portable")));
        end
    end

    methods (Test)
        function passes(~, check)
            feval(check);
        end
    end
end
