classdef TrimTest < matlab.unittest.TestCase
    % Trim, equilibrium and unit-consistency checks of the GTM-T2 Simulink model.
    %
    % trimgtm solves for a state and control setting with zero linear and
    % angular accelerations. These tests check the solution three ways:
    % against the requested targets, by flying it (an equilibrium must stay
    % put), and against relations that follow from the units alone (true vs.
    % equivalent airspeed in the standard atmosphere, the bank angle of a
    % coordinated turn).

    properties (Constant)
        DesignDir = fullfile(fileparts(fileparts(mfilename("fullpath"))), "gtm_design")
        Kt = 1852/3600/0.3048   % ft/s per knot
        G = 32.17405            % ft/s^2, gravity used by the model
    end

    properties (TestParameter)
        tas = struct("kt80", 80, "kt100", 100, "kt120", 120)
    end

    methods (TestClassSetup)
        function loadModel(tc)
            here = pwd;
            tc.addTeardown(@() cd(here));
            cd(tc.DesignDir);
            import matlab.unittest.fixtures.PathFixture
            for d = ["config", "mfiles", "obj", "libs", "analysis"]
                tc.applyFixture(PathFixture(fullfile(tc.DesignDir, d)));
            end
            load_system(fullfile(tc.DesignDir, "gtm_design.slx"));
            tc.addTeardown(@() bdclose("all"));
        end
    end

    methods (Test)
        function levelTrimMeetsTargets(tc, tas)
            [~, Tc, err] = tc.trimAt(struct("tas", tas, "gamma", 0));
            tc.verifyLessThan(err, 1e-6, "trim residual");
            tc.verifyEqual(Tc.tas, tas, "AbsTol", 1e-6);
            tc.verifyEqual(Tc.gamma, 0, "AbsTol", 1e-6);
            tc.verifyEqual(Tc.beta, 0, "AbsTol", 1e-6);
            tc.verifyEqual([Tc.pdeg Tc.qdeg Tc.rdeg], [0 0 0], "AbsTol", 1e-6);
        end

        function levelTrimIsAnEquilibrium(tc, tas)
            % Fly the trimmed condition open loop: velocities and rates must not drift.
            MWS = tc.trimAt(struct("tas", tas, "gamma", 0));
            loadmws(MWS, "gtm_design");
            [t, x] = sim("gtm_design", [0 10]);
            tc.assertGreaterThanOrEqual(t(end), 10 - 1e-9);
            % Largest change over the flight; latitude/longitude change as it flies.
            dev = max(abs(x(:, 1:12) - x(1, 1:12)), [], 1);
            tc.verifyLessThan(dev(1:3), 1e-5, "body velocities drift (ft/s)");
            tc.verifyLessThan(dev(4:6), 1e-8, "body rates drift (rad/s)");
            tc.verifyLessThan(dev([10 11 12]), 1e-8, "attitude drift (rad)");
            tc.verifyLessThan(dev(9), 1e-5, "altitude drift (ft)");
        end

        function airspeedsFollowStandardAtmosphere(tc)
            % tas (kt) from the body velocities in ft/s, and eas = tas*sqrt(sigma)
            % with sigma of the 1976 standard atmosphere at the trim altitude.
            [MWS, Tc] = tc.trimAt(struct("tas", 100, "gamma", 0));
            % The model converts with 0.592487 kt per ft/s, exact to 5e-6.
            V = norm(MWS.StatesInp(1:3));
            tc.verifyEqual(V/tc.Kt, Tc.tas, "RelTol", 1e-5, "|V| (ft/s) vs tas (kt)");
            h = MWS.StatesInp(9)*0.3048;                    % m
            sigma = (1 - 0.0065*h/288.15)^(9.80665/(287.05287*0.0065) - 1);
            tc.verifyEqual(Tc.eas/Tc.tas, sqrt(sigma), "RelTol", 1e-4, "eas/tas");
        end

        function coordinatedTurnBankAngle(tc)
            % Level, zero-sideslip steady turn: tan(phi) = (V*psidot/g)/cos(alpha).
            % The relation ignores Earth rotation and any side force at zero
            % sideslip, so it holds to about 0.2 %; a unit error (deg/rad,
            % kt/ft/s) would be off by a large factor.
            yawrate = 10;   % deg/s
            [~, Tc, err] = tc.trimAt(struct("tas", 100, "gamma", 0, "yawrate", yawrate));
            tc.assertLessThan(err, 1e-6, "turn trim residual");
            Gturn = 100*tc.Kt*yawrate*pi/180/tc.G;
            tc.verifyEqual(Tc.yawrate, yawrate, "AbsTol", 1e-6);
            tc.verifyEqual(Tc.beta, 0, "AbsTol", 1e-6);
            tc.verifyEqual(tand(Tc.roll), Gturn/cosd(Tc.alpha), "RelTol", 1e-2);
        end

        function trimReportsEulerRatesUnderTheirNames(tc)
            % Regression: Trimcond.rollrate and .pitchrate used to be swapped.
            [~, Tc, err] = tc.trimAt(struct("tas", 100, "gamma", 0, "pitchrate", 3));
            tc.assertLessThan(err, 1e-6, "pull-up trim residual");
            tc.verifyEqual(Tc.pitchrate, 3, "AbsTol", 1e-6);
            tc.verifyEqual(Tc.rollrate, 0, "AbsTol", 1e-6);
        end
    end

    methods
        function [MWS, Tc, err] = trimAt(~, target)
            loadmws(init_design("GTM_T2"), "gtm_design");
            [MWS, ~, Tc, err] = trimgtm(target, [], 0);
        end
    end
end
