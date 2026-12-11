function make_costbuild()
% make_costbuild  One-time edit of a COPY of the campaign-2 model for an LQR-only cost baseline
%   (run on the LAB PC, R2022a, in a copy folder such as F:\Users\Abdelhamid\COST, never in the campaign folder).
%   In Control-Routine/State Space Controller:
%     - deletes the blocks "MPC (candidate D)" and "NN_fcn"
%     - feeds their former destinations with Constant 0 blocks:
%         aMPC (Goto2 + "LQR or MPC" in1), qpIter (Goto), qpIterMax (Goto1), aNN ("MPC or NN" in1 + Goto_aNN)
%   With buildID "L2" (useMPC 0, useNN 0) the drive command is the LQR path, exactly as in the campaign L2 build;
%   only the MPC and NN computations are gone. Purpose: Processor Load and map (RAM/flash) WITHOUT MPC and NN.
%   No control recordings with this model.
%
% Before running:  bdclose all; cd F:\Users\Abdelhamid\COST ;  clear; buildID = "L2"; Calculations;
% Usage:           make_costbuild

mdl  = 'A62_SwingUp_Control_MPC_scops';
file = fullfile(pwd, [mdl '.slx']);

%% ---- Pre-checks (nothing is changed if any of these fails) ----
assert(~strcmpi(strip(pwd, 'right', filesep), 'F:\Users\Abdelhamid\MPC'), ...
    'This is the CAMPAIGN folder. Copy it to F:\\Users\\Abdelhamid\\COST and run there.');
assert(contains(upper(pwd), 'COST'), 'Run this from the copy folder (name containing COST), not %s.', pwd);
assert(isfile(file), '%s not found in this folder.', file);
assert(strcmpi(which([mdl '.slx']), file), ...
    'which(%s.slx) points to %s, not to this folder. Remove the campaign folder from the path (rmpath).', mdl, which([mdl '.slx']));
h0 = blobHash(file);
assert(strcmp(h0(1:7), 'fd4f8d6'), 'Model fingerprint is %s, expected fd4f8d6 (campaign-2 copy). Not editing.', h0(1:7));
assert(evalin('base', 'exist(''useMPC'',''var'')') == 1, 'Run  clear; buildID = "L2"; Calculations;  first.');
assert(evalin('base', 'useMPC') == 0, 'useMPC is not 0: run  clear; buildID = "L2"; Calculations;  first.');
if evalin('base', 'exist(''useNN'',''var'')') == 1
    assert(evalin('base', 'useNN') == 0, 'useNN is not 0: run  clear; buildID = "L2"; Calculations;  first.');
end
assert(~bdIsLoaded(mdl), 'A model named %s is open: run  bdclose all  first.', mdl);

load_system('simulink');
open_system(file);
assert(strcmpi(get_param(mdl, 'FileName'), file));

sys = [mdl '/Control-Routine/State Space Controller'];
mpc = 'MPC (candidate D)';
for b = {mpc, 'NN_fcn', 'vClamp', 'Set_Pos', 'Reset', 'LQR or MPC', 'MPC or NN', 'Goto', 'Goto1', 'Goto2', 'Goto_aNN'}
    assert(~isempty(find_system(sys, 'SearchDepth', 1, 'Name', b{1})), 'Block "%s" not found in %s.', b{1}, sys);
end
assert(strcmp(get_param([sys '/Goto2'], 'GotoTag'), 'aMPC'));
assert(strcmp(get_param([sys '/Goto'], 'GotoTag'), 'qpIter'));
assert(strcmp(get_param([sys '/Goto1'], 'GotoTag'), 'qpIterMax'));
assert(strcmp(get_param([sys '/Goto_aNN'], 'GotoTag'), 'aNN'));

%% ---- Remove the connections of the MPC and NN blocks, then the blocks ----
conn = { 'vClamp/1',  [mpc '/1'];   'Set_Pos/1', [mpc '/2'];   'Reset/1', [mpc '/3']; ...
         [mpc '/1'], 'Goto2/1';     [mpc '/1'], 'LQR or MPC/1'; ...
         [mpc '/2'], 'Goto/1';      [mpc '/3'], 'Goto1/1'; ...
         'vClamp/1',  'NN_fcn/1';   'Set_Pos/1', 'NN_fcn/2';   'Reset/1', 'NN_fcn/3'; ...
         'NN_fcn/1',  'MPC or NN/1'; 'NN_fcn/1', 'Goto_aNN/1' };
for k = 1:size(conn, 1)
    delete_line(sys, conn{k, 1}, conn{k, 2});
end
delete_block([sys '/' mpc]);
delete_block([sys '/NN_fcn']);

%% ---- Constant 0 sources in their place ----
add_block('simulink/Sources/Constant', [sys '/zero_aMPC'],      'Value', '0', 'Position', [430  40 460  60]);
add_block('simulink/Sources/Constant', [sys '/zero_qpIter'],    'Value', '0', 'Position', [430  80 460 100]);
add_block('simulink/Sources/Constant', [sys '/zero_qpIterMax'], 'Value', '0', 'Position', [430 120 460 140]);
add_block('simulink/Sources/Constant', [sys '/zero_aNN'],       'Value', '0', 'Position', [430 -200 460 -180]);
add_line(sys, 'zero_aMPC/1',      'Goto2/1',      'autorouting', 'on');
add_line(sys, 'zero_aMPC/1',      'LQR or MPC/1', 'autorouting', 'on');
add_line(sys, 'zero_qpIter/1',    'Goto/1',       'autorouting', 'on');
add_line(sys, 'zero_qpIterMax/1', 'Goto1/1',      'autorouting', 'on');
add_line(sys, 'zero_aNN/1',       'MPC or NN/1',  'autorouting', 'on');
add_line(sys, 'zero_aNN/1',       'Goto_aNN/1',   'autorouting', 'on');

%% ---- Update Diagram (Ctrl+D) ----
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
h1 = blobHash(file);
fprintf('\nCOST-ONLY model saved in %s\nfd4f8d6 -> cost-only .slx fingerprint %s\n', pwd, h1(1:7));
fprintf('Next:  clear; buildID = "L2"; Calculations;   then Ctrl+B. No recordings with this model.\n');
end

function h = blobHash(f)
% git blob SHA-1 of a binary file, same as the LAB CHECK in Calculations.m
fid = fopen(f, 'r');  assert(fid > 0, 'Cannot open %s', f);
d = fread(fid, Inf, '*uint8');  fclose(fid);
md = java.security.MessageDigest.getInstance('SHA-1');
md.update(typecast(uint8([sprintf('blob %d', numel(d)), 0]), 'int8'));
md.update(typecast(d(:), 'int8'));
h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8')).', 1, []));
end
