% Step A + NN parity check. Run at home (R2025b), from the repo root:
%   clear; buildID = "M2"; Calculations; run('nn/matlab/stepA_check.m')
% (A) V1+ as on the chip (mpcmoveCodeGeneration, same calls as the MPC block) vs lnsim's V1+.
% (B) NN_D.m in MATLAB vs the Python network on the same states.
here = fileparts(mfilename('fullpath'));
S = readmatrix(fullfile(here, 'stepA_states.csv'));
n = size(S,1); aTB = zeros(n,1); aNN = zeros(n,1);
for i = 1:n
    z = single(S(i,1:4)'); r = single(S(i,5));
    sd = mpcState0; od = mpcOnline;
    od.signals.ym  = [z(1); z(3)];
    od.signals.ref = [r single(0) single(0) r*single(zRefD)];
    sd.Plant = z;
    aTB(i) = double(mpcmoveCodeGeneration(mpcCore, sd, od));
    clear NN_D; aNN(i) = NN_D(double(z), double(r)*1000, true, 5);
end
eA = aTB - S(:,6); eB = aNN - S(:,7);
fprintf('STEP A  toolbox V1+ vs lnsim V1+: n = %d, RMS %.4f, max %.4f m/s^2, >0.1: %d\n', n, rms(eA), max(abs(eA)), sum(abs(eA) > 0.1));
fprintf('PARITY  NN_D (MATLAB) vs Python : RMS %.2e, max %.2e m/s^2\n', rms(eB), max(abs(eB)));
bad = find(abs(eA) > 0.1);
fprintf('Rows with |toolbox - lnsim| > 0.1:\n   row        x     xdot      phi   phidot        r  a_lnsim a_toolbox    a_net\n');
for k = bad', fprintf('%6d %8.4f %8.4f %8.4f %8.4f %8.4f %8.3f %9.3f %8.3f\n', k, S(k,1:6), aTB(k), S(k,7)); end
writematrix([S aTB aNN], fullfile(here, 'stepA_result.csv'));
