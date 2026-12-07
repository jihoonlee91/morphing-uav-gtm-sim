classdef ExamplesTest < matlab.unittest.TestCase
    % NASA's example1 with the morphing model: a 1-deg antisymmetric morphing
    % doublet (aileron channels) is flown in the nonlinear simulation and in
    % the model linearized by linmodel, and the lateral responses must agree.
    % This keeps linmodel and the example's input path working.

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

            % max |nonlinear - linear| / max excursion, for u v w p q r
            fit = evalin("base", "fit");
            tc.verifyLessThan(fit([2 4 6]), 0.2, ...
                "v, p, r of the linear model vs. the nonlinear simulation");
            tc.verifyEqual(get_param("gtm_design/Subsystem2/Constant", "BlockType"), ...
                'Constant', "example1 must restore the command block");
        end
    end
end
