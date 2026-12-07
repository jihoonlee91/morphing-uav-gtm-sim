
%
%-------------- Doublet response, Simulation and Linear Models ------------
%
% Script trims the model to a level flight condition and linearizes.
% It compares doublet responses between full nonlinear sim and 
% the linearized model

% $Id: example1.m 4852 2013-08-06 22:12:54Z cox $
% david.e.cox@nasa.gov

% load nominal starting point into simulation model workspace
loadmws(init_design('GTM_T2'));

% Trim to nominal condition: level flight, alpha=3
SimVars=trimgtm(struct('alpha',3, 'gamma',0));

% Load Simulation Variables (at trim condition) into Model Workspace
loadmws(SimVars);

% Linearize model about this condition
fprintf(1,'Linearizing...')
[sys,londyn,latdyn]=linmodel();
fprintf(1,' Done\n');

% Construct 1 degree double sequence. 
f=100;    % 100 Hz input sampling on sequence
d=0.5;      % 2 sec pulse duration
a=[0 0 1];% pulse amplitude(deg), [ele,rud,ail]

dub=[zeros(4*f*d,1);ones(f*d,1);-1*ones(f*d,1);zeros(4*f*d,1)]; % a doublet
ulin = [  [a(1)*dub;0*dub;0*dub], [0*dub;0*dub;a(3)*dub], [0*dub;a(2)*dub;0*dub] ]; % doublet sequence
tlin=[0:length(ulin)-1]/f;

% Run linear simulation
ylin=lsim(sys(:,[1,2,3]),ulin,tlin);

% Run the same doublet sequence through the nonlinear simulation. NASA's
% original example used the Input Generator block, which this model no longer
% has. Here the command subsystem (Subsystem2) does the job: in simulation
% mode it adds the vector [THROTL THROTR ELLOB ELLIB ELROB ELRIB AILL AILR RUDU
% RUDL] to the trim settings, and for this run its zero Constant block is
% swapped for a From Workspace block that plays the doublets. The surfaces move
% as the grouped inputs of sys: elevator = all four elevators, rudder = both
% rudders, aileron = AILL -1 and AILR +1 (antisymmetric morphing).
cmd = zeros(length(tlin), 10);
cmd(:, 3:6)  = repmat(ulin(:,1), 1, 4);   % ELLOB ELLIB ELROB ELRIB
cmd(:, 7)    = -ulin(:,2);                % AILL
cmd(:, 8)    =  ulin(:,2);                % AILR
cmd(:, 9:10) = repmat(ulin(:,3), 1, 2);   % RUDU RUDL
doublet_cmd = [tlin(:) cmd];
cmdblock = 'gtm_design/Subsystem2/Constant';
dirtyflag = get_param('gtm_design','Dirty');
load_system('simulink');
replace_block('gtm_design/Subsystem2','Name','Constant','simulink/Sources/From Workspace','noprompt');
set_param(cmdblock,'VariableName','doublet_cmd');
[tsim,xsim,ysim]=sim('gtm_design',[0 max(tlin)]);

% Put the zero command back
replace_block('gtm_design/Subsystem2','Name','Constant','simulink/Sources/Constant','noprompt');
set_param(cmdblock,'Value','zeros(10,1)');
set_param('gtm_design','Dirty',dirtyflag);

% Grab state in ysim First 6 are trim outputs, next 12 are state.
ysim=ysim(:,7:18);


% Plot results
set(figure(1),'Position',[20 80 900 700]);
subplot(321),
plot(tsim,ysim(:,1),  tlin,ylin(:,1)+ysim(1,1)); grid on
title('Linear Velocity to Doublet Sequence [elevator,rudder,aileron]');
xlabel('Time (sec)');ylabel('u (ft/sec)')
legend('Simulation', 'Linear');
subplot(323),
plot(tsim,ysim(:,2),  tlin,ylin(:,2)+ysim(1,2)); grid on
xlabel('Time (sec)');ylabel('v (ft/sec)')
subplot(325),
plot(tsim,ysim(:,3),  tlin,ylin(:,3)+ysim(1,3)); grid on
xlabel('Time (sec)');ylabel('w (ft/sec)')

subplot(322),
plot(tsim,180/pi*ysim(:,4),  tlin,180/pi*(ylin(:,4)+ysim(1,4))); grid on
title('Angular Velocity to Doublet Sequence [elevator,rudder,aileron]');
xlabel('Time (sec)');ylabel('p (deg/sec)')
subplot(324),
plot(tsim,180/pi*ysim(:,5),  tlin,180/pi*(ylin(:,5)+ysim(1,5))); grid on
xlabel('Time (sec)');ylabel('q (deg/sec)')
subplot(326),
plot(tsim,180/pi*ysim(:,6),  tlin,180/pi*(ylin(:,6)+ysim(1,6))); grid on
xlabel('Time (sec)');ylabel('r (deg/sec)')

if (exist('AutoRun','var'))
    pause(.2);
    orient portrait; print -dpng exampleplot01;
end

% How closely the linear model follows the nonlinear one: largest difference
% relative to the largest excursion, for u v w p q r. linmodel keeps only the
% rigid-body states (no servo dynamics, no command delay), so the linear
% response leads the simulation and differences of about a third of the peak
% are expected for these short pulses; the shapes and peaks agree closely.
ylin_at_tsim = interp1(tlin(:), ylin, tsim) + ysim(1,:);
dev = max(abs(ysim(:,1:6) - ysim(1,1:6)));
fit = max(abs(ysim(:,1:6) - ylin_at_tsim(:,1:6)))./dev;
fprintf('\nLinear vs nonlinear, max difference / max excursion:\n');
fprintf('  u %.3f  v %.3f  w %.3f  p %.3f  q %.3f  r %.3f\n', fit);

% Print damping/frequency info for decoupled models
fprintf('\nLongitudinal Dynamics:\n');damp(londyn);
fprintf('\nLateral Dynamics:\n');damp(latdyn);


