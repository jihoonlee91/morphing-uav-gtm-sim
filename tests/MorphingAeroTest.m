classdef MorphingAeroTest < matlab.unittest.TestCase
    % Wingtip-morphing aerodynamic increments of the Simulink model.
    %
    % The morphing aerodynamics live in gtm_design/GTM_T2/Aero/Control Surfaces/
    % Ailerons, whose left/right aileron channels carry the morphing commands
    % (+-25 = +-25 % of the semi-span). The subsystem is copied into a small
    % harness model and evaluated at single flight states, then checked against
    % physics and against the plain-MATLAB reference
    % gtm_design/mfiles/morphing_increments.m.

    properties (Constant)
        DesignDir = fullfile(fileparts(fileparts(mfilename("fullpath"))), "gtm_design")
        Harness = "morphing_harness"
        Span = 6.8488     % ft, MWS.b
        Chord = 0.9153    % ft, MWS.Cbar
        Tas = 100         % kt
        Mirror = [1; -1; 1; -1; 1; -1]   % lateral components change sign
    end

    properties
        Aero
    end

    properties (TestParameter)
        % [alpha beta p q r], deg and rad/s
        state = struct( ...
            "level",    [4   0  0    0    0], ...
            "sideslip", [6   5  0    0    0], ...
            "rolling",  [4   0  0.6  0    0], ...
            "pitching", [4   0  0    0.3  0], ...
            "combined", [10 -7 -0.5  0.2  0.3])
        % [left right] morphing commands
        command = struct( ...
            "leftRetracted",  [25 0], ...
            "rightRetracted", [0 25], ...
            "symmetric",      [20 20], ...
            "antisymmetric",  [-15 15])
    end

    methods (TestClassSetup)
        function buildHarness(tc)
            here = pwd;
            tc.addTeardown(@() cd(here));
            cd(tc.DesignDir);
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(tc.DesignDir, "mfiles")));
            tc.Aero = load(fullfile(tc.DesignDir, "config", "T2_polynomial_aerodatabase.mat"));

            load_system(fullfile(tc.DesignDir, "gtm_design.slx"));
            tc.addTeardown(@() bdclose("all"));
            h = tc.Harness;
            if bdIsLoaded(h)
                close_system(h, 0);
            end
            new_system(h);
            add_block("gtm_design/GTM_T2/Aero/Control Surfaces/Ailerons", h + "/Ailerons");

            % Inputs of the subsystem: 1 alpha, 2 beta, 3 TAS, 4 AC_Params (bus),
            % 5 AILL, 6 AILR, 7 pqr.
            ports = ["alpha", "beta", "TAS", "", "AILL", "AILR", "pqr"];
            for k = [1 2 3 5 6 7]
                add_block("simulink/Sources/Constant", h + "/" + ports(k), "Value", "h_" + ports(k));
                add_line(h, ports(k) + "/1", "Ailerons/" + k);
            end
            % AC_Params bus: the block only selects B and Cbar from it.
            add_block("simulink/Sources/Constant", h + "/B", "Value", "h_B");
            add_block("simulink/Sources/Constant", h + "/Cbar", "Value", "h_Cbar");
            add_block("simulink/Signal Routing/Bus Creator", h + "/AC_Params", "Inputs", "2");
            set_param(add_line(h, "B/1", "AC_Params/1"), "Name", "B");
            set_param(add_line(h, "Cbar/1", "AC_Params/2"), "Name", "Cbar");
            add_line(h, "AC_Params/1", "Ailerons/4");
            add_block("simulink/Sinks/Out1", h + "/Left");
            add_block("simulink/Sinks/Out1", h + "/Right");
            add_line(h, "Ailerons/1", "Left/1");
            add_line(h, "Ailerons/2", "Right/1");
            set_param(h, "SolverType", "Fixed-step", "Solver", "FixedStepDiscrete", ...
                "FixedStep", "1", "StopTime", "0");

            ws = get_param(h, "ModelWorkspace");
            ws.assignin("Aero", tc.Aero);
            ws.assignin("h_TAS", tc.Tas);
            ws.assignin("h_B", tc.Span);
            ws.assignin("h_Cbar", tc.Chord);
        end
    end

    methods (Test)
        function matchesReference(tc, state, command)
            [left, right] = tc.evaluate(state, command);
            [refLeft, refRight] = morphing_increments(tc.Aero, state(1), state(2), tc.Tas, ...
                state(3:5), command(1), command(2), tc.Span);
            tc.verifyEqual(left, refLeft, "AbsTol", 1e-10, "left-wing increment");
            tc.verifyEqual(right, refRight, "AbsTol", 1e-10, "right-wing increment");
        end

        function mirrorSymmetric(tc, state, command)
            % Swapping the commands and mirroring the state (beta, p, r change
            % sign) must mirror the total increment.
            [left, right] = tc.evaluate(state, command);
            [leftM, rightM] = tc.evaluate(state.*[1 -1 -1 1 -1], fliplr(command));
            tc.verifyEqual(left + right, tc.Mirror.*(leftM + rightM), "AbsTol", 1e-10);
        end

        function pitchRateLeavesIncrementsUnchanged(tc)
            % The morphing increments only use the roll-rate data; a pitch rate
            % must not produce a rolling moment.
            [l0, r0] = tc.evaluate([4 0 0 0 0], [25 -25]);
            [lq, rq] = tc.evaluate([4 0 0 0.3 0], [25 -25]);
            tc.verifyEqual(lq + rq, l0 + r0, "AbsTol", 1e-12);
        end

        function symmetricRetractionReducesRollDamping(tc)
            % Retracting both tips removes roll damping on both sides: in a
            % positive roll the increment is a positive rolling moment, the
            % same from each side.
            p = 0.6;
            [l0, r0] = tc.evaluate([4 0 0 0 0], [25 25]);
            [lp, rp] = tc.evaluate([4 0 p 0 0], [25 25]);
            dLeft = lp(4) - l0(4);
            dRight = rp(4) - r0(4);
            tc.verifyGreaterThan(dLeft, 0, "left tip");
            tc.verifyEqual(dRight, dLeft, "RelTol", 1e-9, "right tip must match the left tip");
        end
    end

    methods
        function [left, right] = evaluate(tc, state, command)
            ws = get_param(tc.Harness, "ModelWorkspace");
            ws.assignin("h_alpha", state(1));
            ws.assignin("h_beta", state(2));
            ws.assignin("h_pqr", state(3:5).');
            ws.assignin("h_AILL", command(1));
            ws.assignin("h_AILR", command(2));
            out = sim(tc.Harness, "SaveOutput", "on", "OutputSaveName", "yout", ...
                "SaveFormat", "Array", "SaveTime", "off");
            y = out.get("yout");
            left = y(end, 1:6).';
            right = y(end, 7:12).';
        end
    end
end
