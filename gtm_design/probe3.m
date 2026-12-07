% PROBE 3 (temporary): command-vector mapping of Subsystem2 in simulation mode
set(0,'DefaultFigureVisible','off');
setup;
loadmws(init_design('GTM_T2'));
SimVars = trimgtm(struct('alpha',3,'gamma',0),[],0);
loadmws(SimVars);
blk = 'gtm_design/Subsystem2/Constant';
sim('gtm_design',[0 1]);
names = fieldnames(simout.surf);
base = cellfun(@(n) simout.surf.(n).Data(end), names);
fprintf('PROBE3 trim surf: %s\n', strjoin(arrayfun(@(i) sprintf('%s=%.4f', names{i}, base(i)), 1:numel(names), 'UniformOutput', false), ' '));
for k = 1:10
  v = zeros(10,1); v(k) = 1;
  set_param(blk,'Value',mat2str(v));
  sim('gtm_design',[0 1]);
  val = cellfun(@(n) simout.surf.(n).Data(end), names);
  d = val - base; idx = find(abs(d) > 1e-6);
  fprintf('PROBE3 cmd %2d -> %s\n', k, strjoin(arrayfun(@(i) sprintf('%s:%+.4f', names{i}, d(i)), idx(:)', 'UniformOutput', false), ' '));
end
set_param(blk,'Value','zeros(10,1)');
% replace_block feasibility
replace_block('gtm_design/Subsystem2','Name','Constant','simulink/Sources/From Workspace','noprompt');
fprintf('PROBE3 replaced: %s\n', get_param(blk,'BlockType'));
t = (0:0.01:2)'; u = zeros(numel(t),10); u(t>=0.5 & t<1,5) = 1;
probe_cmd = [t u]; assignin('base','probe_cmd',probe_cmd);
set_param(blk,'VariableName','probe_cmd');
sim('gtm_design',[0 2]);
a = simout.surf.AILL.Data; tt = simout.surf.AILL.Time;
fprintf('PROBE3 fromws AILL at t=0.25,0.75,1.5: %.4f %.4f %.4f\n', interp1(tt,a,0.25), interp1(tt,a,0.75), interp1(tt,a,1.5));
replace_block('gtm_design/Subsystem2','Name','Constant','simulink/Sources/Constant','noprompt');
set_param(blk,'Value','zeros(10,1)');
fprintf('PROBE3 restored: %s %s\n', get_param(blk,'BlockType'), get_param(blk,'Value'));
