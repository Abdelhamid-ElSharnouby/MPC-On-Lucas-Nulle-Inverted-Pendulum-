% Step A + NN parity check. Run at home (R2025b), from the repo root:
%   clear; buildID = "M2"; Calculations; run('nn/matlab/stepA_check.m')
% (A) V1+ as on the chip (mpcmoveCodeGeneration, same calls as the MPC block) vs lnsim's V1+.
% (B) NN_D.m in MATLAB vs the Python network on the same states.
S = readmatrix('nn/matlab/stepA_states.csv');
n = size(S,1); aTB = zeros(n,1); aNN = zeros(n,1);
addpath('nn/matlab'); clear NN_D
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
writematrix([S aTB aNN], 'nn/matlab/stepA_result.csv');
