classdef IntegratorTest < matlab.unittest.TestCase
    % Accuracy of the fixed-step integration (ode3, step = MWS.Timestep, 1/200 s).
    %
    % A 5 s free response (from 100 kt level trim with beta = 4 deg and
    % q = 5 deg/s) is flown with the default step, with smaller steps, and
    % with a reference step of 1/6400 s. The error must shrink as the step
    % shrinks and be small at the default step. The aerodynamic tables are
    % interpolated linearly, so the right-hand side has kinks and the observed
    % convergence is close to second order rather than ode3's nominal third
    % order; the test asks for at least order 1.5 on the body velocities and
    % the altitude. The rate and attitude errors are near 1e-6 already at the
    % coarsest step, too close to the round-off floor of the reference (about
    % 1e-8) for a clean slope, so they are bounded in absolute terms only.

    properties (Constant)
        DesignDir = fullfile(fileparts(fileparts(mfilename("fullpath"))), "gtm_design")
        Steps = 1./[100 200 400 800]   % s; 1/200 is the model default
        ReferenceStep = 1/6400          % s
        Duration = 5                    % s
    end

    properties
        Errors   % rows: Steps; columns: max error in [u v w], [p q r], [phi theta psi], h
    end

    methods (TestClassSetup)
        function flyAtAllSteps(tc)
            here = pwd;
            tc.addTeardown(@() cd(here));
            cd(tc.DesignDir);
            import matlab.unittest.fixtures.PathFixture
            for d = ["config", "mfiles", "obj", "libs", "analysis"]
                tc.applyFixture(PathFixture(fullfile(tc.DesignDir, d)));
            end
            load_system(fullfile(tc.DesignDir, "gtm_design.slx"));
            tc.addTeardown(@() bdclose("all"));

            loadmws(init_design("GTM_T2"), "gtm_design");
            [MWS, ~, ~, err] = trimgtm(struct("tas", 100, "gamma", 0), [], 0);
            tc.assertLessThan(err, 1e-6, "trim residual");
            MWS = seteomic(MWS, "beta", 4, "q", 5);

            ref = tc.finalState(MWS, tc.ReferenceStep);
            tc.Errors = zeros(numel(tc.Steps), 4);
            for i = 1:numel(tc.Steps)
                e = abs(tc.finalState(MWS, tc.Steps(i)) - ref);
                tc.Errors(i, :) = [max(e(1:3)) max(e(4:6)) max(e(10:12)) e(9)];
            end
        end
    end

    methods (Test)
        function errorShrinksWithStep(tc)
            % Least-squares slope of log(error) vs log(step).
            for k = [1 4]
                p = polyfit(log(tc.Steps(:)), log(tc.Errors(:, k)), 1);
                tc.verifyGreaterThan(p(1), 1.5, sprintf("observed order, column %d of %s", ...
                    k, mat2str(tc.Errors, 3)));
            end
        end

        function defaultStepIsAccurate(tc)
            e = tc.Errors(tc.Steps == 1/200, :);
            tc.verifyLessThan(e(1), 1e-3, "velocity error at 1/200 s (ft/s)");
            tc.verifyLessThan(e(2), 5e-5, "rate error at 1/200 s (rad/s)");
            tc.verifyLessThan(e(3), 1e-4, "attitude error at 1/200 s (rad)");
            tc.verifyLessThan(e(4), 1e-2, "altitude error at 1/200 s (ft)");
        end
    end

    methods
        function x = finalState(tc, MWS, h)
            MWS.Timestep = h;   % sets the solver step and the discrete sample times
            loadmws(MWS, "gtm_design");
            [t, X] = sim("gtm_design", [0 tc.Duration]);
            tc.assertEqual(t(end), tc.Duration, "AbsTol", 1e-9);
            x = X(end, 1:12);
        end
    end
end
