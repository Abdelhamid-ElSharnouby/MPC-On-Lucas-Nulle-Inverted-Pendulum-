function plotRuns(files, names, tWin, outFile, showEstimate)
% plotRuns  Compare recorded LN Scope runs, one column per run.
% Rows: cart position, cart speed, command, pendulum angle.
% Only samples with the balancing controller active are drawn.
%
%   files         cell array of CSV files
%   names         cell array of column titles; must start with the controller
%                 ID (L1, L2, M1, M2, M3 or N1), which selects the command signal
%   tWin          [t0 t1] window per run in s, one row per file, or one row for all
%   outFile       e.g. 'ch4_step_m2_m3.pdf'  ('' = do not save)
%   showEstimate  true = also plot the observer speed (default true)
%
% Example (Figure 4.3 of the draft, run from the repo root):
%   d = 'data/2026-11-24/';
%   plotRuns({[d 'M2_B_m100p100_r1.csv'], [d 'M3_B_m100p100_r1.csv']}, ...
%            {'M2 (with speed limit)', 'M3 (without speed limit)'}, [0 1.5], 'ch4_step_m2_m3.pdf');

if nargin < 5, showEstimate = true; end
n = numel(files);
if size(tWin,1) == 1, tWin = repmat(tWin, n, 1); end
blue = [0.10 0.30 0.60];  red = [0.80 0.10 0.10];  grey = [0.5 0.5 0.5];
ylab = {'position [mm]', 'cart speed [m/s]', 'command [m/s^2]', 'angle [deg]'};

fig = figure('Units', 'centimeters', 'Position', [2 2 16 14]);
if exist('theme', 'file') || exist('theme', 'builtin'), theme(fig, 'light'); end   % R2025a+: no dark theme
tl  = tiledlayout(fig, 4, n, 'TileSpacing', 'compact', 'Padding', 'compact');
ax  = gobjects(4, n);

lo  = inf(4, 1);  hi = -inf(4, 1);               % y range per row, over all runs

for c = 1:n
    s   = readScope(files{c});
    id  = upper(extractBefore([names{c} '   '], 3));
    switch id(1)
        case 'L', cmd = s.aLQR;
        case 'M', cmd = s.aMPC;
        case 'N', cmd = s.aNN;
        otherwise, error('Name "%s" must start with L1, L2, M1, M2, M3 or N1.', names{c});
    end
    if all(isnan(cmd)), warning('%s: command signal of %s is not in the file.', files{c}, id); end
    v   = gradient(s.Pos/1000, s.t);             % encoder speed, central difference (50 ms)
    in  = s.t >= tWin(c,1) & s.t <= tWin(c,2);
    t   = s.t(in) - tWin(c,1);
    on  = s.Balance(in) > 50;                    % balancing controller active
    off = find(diff(on) == -1, 1);               % last sample before a drop
    Y   = {s.Pos(in), v(in), cmd(in), s.Phi(in)};
    vh  = s.x_dot(in);
    vh(~on) = NaN;                               % plot only while the controller is active
    for r = 1:4
        Y{r}(~on) = NaN;
        lo(r) = min(lo(r), min(Y{r}));  hi(r) = max(hi(r), max(Y{r}));
        ax(r,c) = nexttile(tl, (r-1)*n + c);  hold on;  grid on;  box off
        if r == 2
            yline([-0.5 0.5], ':', 'Color', [0.2 0.2 0.2], 'LineWidth', 1, 'HandleVisibility', 'off');
            if showEstimate
                hE = plot(t, vh, '--', 'Color', red, 'LineWidth', 1.3);
                lo(r) = min(lo(r), min(vh));  hi(r) = max(hi(r), max(vh));
            end
        end
        hB = plot(t, Y{r}, '-', 'Color', blue, 'LineWidth', 1.3);
        if r == 2 && c == 1, hEnc = hB; end
        if ~isempty(off)
            xl = xline(t(off+1), '--', 'Color', grey, 'HandleVisibility', 'off');
            if r == 1
                xl.Label = 'dropped';  xl.LabelOrientation = 'horizontal';
                xl.LabelVerticalAlignment = 'bottom';
            end
        end
        if r == 1, title(names{c}, 'FontWeight', 'normal'); end
        if c == 1, ylabel(ylab{r}); end
        if r == 4, xlabel('time [s]'); end
        xlim([0 diff(tWin(c,:))]);
    end
end
for r = 1:4                                      % same scale for every run, with a margin
    d = 0.08*(hi(r) - lo(r));
    set(ax(r,:), 'YLim', [lo(r)-d, hi(r)+d]);
end
set(ax, 'TickDir', 'out');
if showEstimate                                  % one legend above the plots
    lgd = legend(ax(2,1), [hEnc hE], {'cart speed from encoder', 'cart speed from observer'}, ...
                 'Orientation', 'horizontal', 'Box', 'off', 'AutoUpdate', 'off');
    lgd.Layout.Tile = 'north';
end
set(findall(fig, '-property', 'FontName'), 'FontName', 'Times New Roman');
set(findall(fig, '-property', 'FontSize'), 'FontSize', 10);

drawnow                                          % same grid lines in every row and column
for c = 1:n
    xt = ax(4,c).XTick;
    set(ax(:,c), 'XTick', xt);  set(ax(1:3,c), 'XTickLabel', {});
end
for r = 1:4
    yt = ax(r,1).YTick;
    set(ax(r,:), 'YTick', yt);
    if n > 1, set(ax(r,2:end), 'YTickLabel', {}); end
end
if ~isempty(outFile), exportgraphics(fig, outFile, 'ContentType', 'vector', 'BackgroundColor', 'white'); end
end

function s = readScope(f)
% Reads an LN Scope CSV by column NAME, because the column order changes.
fid = fopen(f, 'r');  assert(fid > 0, 'Cannot open %s', f);
b = fread(fid, Inf, '*uint8')';  fclose(fid);
L = splitlines(string(char(b(b ~= 0))));         % drop the NUL bytes of the export
h = strip(strip(split(L(1), ';')), '"');
R = zeros(0, numel(h));
for k = 2:numel(L)
    p = split(L(k), ';');
    if isnan(str2double(p(1))), continue, end
    q = nan(1, numel(h));  m = min(numel(h), numel(p));
    q(1:m) = str2double(p(1:m));  R(end+1,:) = q; %#ok<AGROW>
end
s.t = R(:,1);
want  = {'Pos', 'Phi', 'Balance', 'x_dot', 'phi_dot', 'aMPC', 'aLQR', 'aNN', 'qpIter'};
scale = [ 1      1      1          1e-3     1          1e-2    1e-2    1e-2   1 ];   % scope units -> SI
for k = 1:numel(want)
    j = find(startsWith(h, want{k}), 1);
    if isempty(j), s.(want{k}) = nan(size(s.t)); else, s.(want{k}) = R(:,j)*scale(k); end
end
end
