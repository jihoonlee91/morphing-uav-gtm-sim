classdef ExamplesTest < matlab.unittest.TestCase
    % NASA's example1 with the morphing model: a 1-deg antisymmetric morphing
    % doublet (aileron channels) is flown in the nonlinear simulation and in
    % the model linearized by linmodel, and the lateral responses must agree.
    % This keeps linmodel and the example's input path working.
    %
    % linmodel keeps only the 12 rigid-body states: the 5 Hz servo models and
    % the 10 ms command delay of the simulation are truncated, so the linear
    % response leads the nonlinear one and point-by-point differences reach
    % about a third of the peak. The test therefore compares the shape
    % (cosine similarity) and the size (peak ratio) of the responses; a wrong
    % sign or a missing input would give a similarity of 0 or below.

    properties (Constant)
        DesignDir = fullfile(fileparts(fileparts(mfilename("fullpath"))), "gtm_design")
    end

    methods (Test)
        function example1LinearModelFollowsSimulation(tc)
            here = pwd;
            tc.addTeardown(@() cd(here));
            visible = get(0, "DefaultFigureVisible");
            set(0, "DefaultFigureVisible", "off");
            tc.addTeardown(@() set(0, "DefaultFigureVisible", visible));
            tc.addTeardown(@() close("all"));
            tc.addTeardown(@() bdclose("all"));
            cd(tc.DesignDir);

            evalin("base", "setup; example1");

            tsim = evalin("base", "tsim");
            ysim = evalin("base", "ysim");   % 12 EOM states after example1
            tlin = evalin("base", "tlin");
            ylin = evalin("base", "ylin");   % deviations from trim
            names = ["u", "v", "w", "p", "q", "r"];
            for k = [2 4 6]   % lateral response to the morphing doublet
                nonlinear = ysim(:, k) - ysim(1, k);
                linear = interp1(tlin(:), ylin(:, k), tsim);
                similarity = (nonlinear.'*linear)/(norm(nonlinear)*norm(linear));
                tc.verifyGreaterThan(similarity, 0.9, "shape of " + names(k));
                tc.verifyEqual(max(abs(nonlinear))/max(abs(linear)), 1, "RelTol", 0.3, ...
                    "peak of " + names(k));
            end
            tc.verifyEqual(get_param("gtm_design/Subsystem2/Constant", "BlockType"), ...
                'Constant', "example1 must restore the command block");
        end
    end
end
