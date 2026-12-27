%% plot_horizon.m  -  Figure 4.2: command sequence planned by M3
% Start of a set-point step from 0 to 100 mm, cart at rest, pendulum upright.

%% 1. Build M3
clear
cd('C:\Users\20100\Desktop\UnsortedFiles\My-GitHub\MPC-On-Lucas-Nulle-Inverted-Pendulum-')
buildID = "M3";
Calculations

%% 2. Planned command sequence
xc = mpcstate(mpcD);
xc.Plant = [0; 0; 0; 0];                             % [x; xdot; phi; phidot]
[~, info] = mpcmove(mpcD, xc, [0; 0], mpcRef(0.1));  % set-point 100 mm
U = info.Uopt(1:20);

fprintf('Planned commands u0..u4: %s m/s^2\n', mat2str(U(1:5)', 4));
assert(max(abs(U(5:20) - U(5))) < 1e-6, 'u4 is not held over the horizon')

%% 3. Plot
fig = figure('Units','centimeters', 'Position',[3 3 14 7]);
theme(fig, 'light')                                  % needs R2025a or newer
ax = axes(fig);  hold(ax,'on');  box(ax,'off')

yline(ax, 0, '-', 'Color',[0.75 0.75 0.75]);
stairs(ax, 0:20, [U(:); U(end)], 'Color',[0.10 0.30 0.60], 'LineWidth',1.6);

for j = 0:3
    text(ax, j+0.5, U(j+1)+0.35, sprintf('u_%d', j), 'HorizontalAlignment','center');
end
text(ax, 12, U(5)+0.40, 'u_4, held for 16 steps', 'HorizontalAlignment','center');

xlim(ax, [0 20]);          ylim(ax, [-5 2]);
xticks(ax, [0:5 10 15 20]); yticks(ax, -5:1:2)
xlabel(ax, 'prediction step j (10 ms each)')
ylabel(ax, 'planned command a [m/s^2]')
set(findall(fig,'-property','FontName'), 'FontName','Times New Roman')
set(findall(fig,'-property','FontSize'), 'FontSize',10)

%% 4. Save
figDir = 'C:\Users\20100\GIU\Bachelor Thesis\BT-Writing\figures';
ax.TickDir = 'out';
exportgraphics(fig, fullfile(figDir,'ch4_horizon.pdf'), 'ContentType','vector', 'BackgroundColor','white')
fprintf('Saved to %s\n', fullfile(figDir,'ch4_horizon.pdf'));