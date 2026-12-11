function add_NN_campaign2()
% add_NN_campaign2  One-time edit of the campaign model for tag campaign-2 (run on the LAB PC, R2022a).
%   Adds to Control-Routine/State Space Controller:
%     - MATLAB Function block NN_fcn:  aNN = double(NN_D(xhat, setpos_mm, enable, 5))
%       inputs = vClamp output (same as K and the MPC block), Set_Pos inport, Reset inport
%     - Switch "MPC or NN" between "LQR or MPC" and the Discrete-Time Integrator (copy of "LQR or MPC":
%       u2 > 0.5), control = Constant useNN  -> only N1 (useNN = 1) changes the drive command
%     - Goto aNN (global, copy of the aMPC Goto)
%   Adds to Control-Routine: From aNN -> Gain 100 -> Live Scope channel 12 (copies of the aMPC chain).
%   Runs Update Diagram (Ctrl+D), saves only if everything passed, closes, prints the new fingerprint.
%
% Before running:  cd F:\Users\Abdelhamid\MPC ;  clear; buildID = "N1"; Calculations;
% Usage:           add_NN_campaign2

mdl  = 'A62_SwingUp_Control_MPC_scops';
file = fullfile(pwd, [mdl '.slx']);
aNNch = 12;                                   % channels 1..11 are used in this model

%% ---- Pre-checks (nothing is changed if any of these fails) ----
assert(isfile(file), 'Run this from the campaign folder (F:\\Users\\Abdelhamid\\MPC): %s not found.', file);
assert(strcmpi(which([mdl '.slx']), file), 'which(%s.slx) does not point to %s.', mdl, file);
assert(strcmpi(which('NN_D.m'), fullfile(pwd, 'NN_D.m')), 'NN_D.m on the path is not the one in this folder.');
hNN = blobHash(fullfile(pwd, 'NN_D.m'), true);
assert(strcmp(hNN(1:7), '78cadae'), 'NN_D.m fingerprint is %s, expected 78cadae (M3 teacher).', hNN(1:7));
h0 = blobHash(file, false);
assert(strcmp(h0(1:7), '9a7fb04'), 'Model fingerprint is %s, expected 9a7fb04 (campaign-1). Not editing.', h0(1:7));
assert(evalin('base', 'exist(''useNN'',''var'')') == 1, 'useNN not in the workspace: run  clear; buildID = "N1"; Calculations;  first.');
if bdIsLoaded(mdl)
    assert(strcmpi(get_param(mdl, 'FileName'), file), 'Another model named %s is open: close it first (bdclose all).', mdl);
    assert(strcmp(get_param(mdl, 'Dirty'), 'off'), 'Model has unsaved changes: close it without saving first.');
end

load_system('simulink');
open_system(file);
assert(strcmpi(get_param(mdl, 'FileName'), file));

cr  = [mdl '/Control-Routine'];
sys = [cr '/State Space Controller'];
integ = sprintf('Discrete-Time\nIntegrator');
assert(isempty(find_system(sys, 'SearchDepth', 1, 'Name', 'NN_fcn')), 'NN_fcn already exists: script was already run.');
for b = {'vClamp', 'Set_Pos', 'Reset', 'LQR or MPC', 'useMPC', 'Goto2', integ}
    assert(~isempty(find_system(sys, 'SearchDepth', 1, 'Name', b{1})), 'Block "%s" not found in %s.', b{1}, sys);
end
assert(strcmp(get_param([sys '/Goto2'], 'GotoTag'), 'aMPC'));
for b = {'From13', 'Gain1', 'aMPC'}
    assert(~isempty(find_system(cr, 'SearchDepth', 1, 'Name', b{1})), 'Block "%s" not found in %s.', b{1}, cr);
end
assert(strcmp(get_param([cr '/From13'], 'GotoTag'), 'aMPC'));
% channel 12 must be free and allowed by the Live Scope mask
used = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'channelNbr', num2str(aNNch));
assert(isempty(used), 'Live Scope channel %d is already used.', aNNch);
dp = get_param([cr '/aMPC'], 'DialogParameters');
if isfield(dp, 'channelNbr') && isfield(dp.channelNbr, 'Enum') && ~isempty(dp.channelNbr.Enum)
    assert(any(strcmp(dp.channelNbr.Enum, num2str(aNNch))), ...
        'Live Scope allows channels {%s}, not %d.', strjoin(dp.channelNbr.Enum, ','), aNNch);
end

%% ---- State Space Controller: NN_fcn, switch, Goto ----
nn = [sys '/NN_fcn'];
add_block('simulink/User-Defined Functions/MATLAB Function', nn, 'Position', [330 -230 470 -170]);
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', nn);
assert(numel(ch) == 1, 'Could not find the NN_fcn chart.');
ch.Script = sprintf(['function aNN = NN_fcn(xhat, setpos_mm, enable)\n' ...
                     '%%#codegen\n' ...
                     'aNN = double(NN_D(xhat, setpos_mm, enable, 5));\n']);
add_line(sys, 'vClamp/1',  'NN_fcn/1', 'autorouting', 'on');   % xhat (clamped), same as K and MPC in1
add_line(sys, 'Set_Pos/1', 'NN_fcn/2', 'autorouting', 'on');   % mm, same as MPC in2
add_line(sys, 'Reset/1',   'NN_fcn/3', 'autorouting', 'on');   % enable, same as MPC in3

add_block([sys '/LQR or MPC'], [sys '/MPC or NN'], 'Position', [745 95 785 175]);   % same criteria/threshold
add_block([sys '/useMPC'],     [sys '/useNN'],     'Position', [665 160 705 180], 'Value', 'useNN');
delete_line(sys, 'LQR or MPC/1', [integ '/1']);
add_line(sys, 'NN_fcn/1',     'MPC or NN/1', 'autorouting', 'on');
add_line(sys, 'useNN/1',      'MPC or NN/2', 'autorouting', 'on');
add_line(sys, 'LQR or MPC/1', 'MPC or NN/3', 'autorouting', 'on');
add_line(sys, 'MPC or NN/1',  [integ '/1'],  'autorouting', 'on');

add_block([sys '/Goto2'], [sys '/Goto_aNN'], 'GotoTag', 'aNN', 'Position', [665 -215 705 -185]);
add_line(sys, 'NN_fcn/1', 'Goto_aNN/1', 'autorouting', 'on');

%% ---- Control-Routine: From aNN -> Gain 100 -> Live Scope ch 12 ----
add_block([cr '/From13'], [cr '/From_aNN'], 'GotoTag', 'aNN', 'Position', [560 -649 600 -621]);
add_block([cr '/Gain1'],  [cr '/Gain_aNN'], 'Position', [655 -650 685 -620]);   % Gain 100 (0.01 m/s^2)
add_block([cr '/aMPC'],   [cr '/aNN'],      'Position', [865 -655 905 -615], 'channelNbr', num2str(aNNch));
add_line(cr, 'From_aNN/1', 'Gain_aNN/1', 'autorouting', 'on');
add_line(cr, 'Gain_aNN/1', 'aNN/1',      'autorouting', 'on');

%% ---- Report the switch settings, then Update Diagram (Ctrl+D) ----
fprintf('MPC or NN: Criteria "%s", Threshold %s, control = %s\n', ...
    get_param([sys '/MPC or NN'], 'Criteria'), get_param([sys '/MPC or NN'], 'Threshold'), ...
    get_param([sys '/useNN'], 'Value'));
fprintf('aNN scope: channel %s, gain %s\n', get_param([cr '/aNN'], 'channelNbr'), get_param([cr '/Gain_aNN'], 'Gain'));
try
    set_param(mdl, 'SimulationCommand', 'update');
catch err
    fprintf(2, '\nUpdate Diagram FAILED - model left open and NOT saved:\n%s\n', err.message);
    fprintf(2, 'Close it without saving:  close_system(''%s'', 0)\n', mdl);
    return
end

%% ---- Save, close, fingerprint ----
save_system(mdl);
close_system(mdl);
h1 = blobHash(file, false);
fprintf('\nSaved %s\nOld fingerprint 9a7fb04 -> NEW .slx fingerprint %s\n', file, h1(1:7));
fprintf('Do NOT open/save the model again before the commit. Copy it to the USB for L3.\n');
end

function h = blobHash(f, isText)
% git blob SHA-1 (text: CRLF -> LF), same as the LAB CHECK in Calculations.m
fid = fopen(f, 'r');  assert(fid > 0, 'Cannot open %s', f);
d = fread(fid, Inf, '*uint8');  fclose(fid);
if isText, d(d == 13) = []; end
md = java.security.MessageDigest.getInstance('SHA-1');
md.update(typecast(uint8([sprintf('blob %d', numel(d)), 0]), 'int8'));
md.update(typecast(d(:), 'int8'));
h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8')).', 1, []));
end
