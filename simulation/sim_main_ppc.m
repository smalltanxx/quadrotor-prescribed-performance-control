function sim_main_ppc()
% Main 3-D prescribed-performance adaptive simulation for the report.
%
% Two cases are run deliberately:
%   1) the theorem-consistent setting: ideal sgn, no actuator saturation,
%      no inner-loop lag, no adaptation filter/projection;
%   2) the engineering setting: first-order inner-loop lag, tanh
%      continuous approximation, acceleration saturation, and a wider
%      boundary layer selected after the control-activity diagnostics.
% All figures are exported as vector SVG.

report_style();
this_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(this_dir, '..', 'figures');
if ~isfolder(out_dir), mkdir(out_dir); end

P = params_main();
C = colors();

% ---------------------------------------------------------------------
% Case 1: theorem-consistent numerical verification
% ---------------------------------------------------------------------
Pth = P;
Pth.use_tanh = false;
Pth.tau = 0;
Pth.umax = Inf;
Pth.T = 60;
Pth.dt = 5e-4;
Pth.adapt_deadzone = 0;
Pth.adapt_tau = 0;
Pth.bhat_max = Inf;
Rth = sim_ppc_case(Pth);
metrics_theory = make_metrics(Rth, 30);
idx30 = find(Rth.t >= 30, 1);
metrics_theory.e_at_30 = Rth.e(idx30, :);
fprintf('\nTheory-consistent run (sgn, no saturation, no inner lag)\n');
disp(metrics_theory);

% ---------------------------------------------------------------------
% Case 2: engineering realization used for the main figures
% ---------------------------------------------------------------------
Pe = P;
Pe.use_tanh = true;
Pe.eps = 0.05;             % chosen after the boundary-layer diagnostics
Pe.tau = 0.06;
Pe.umax = 8;
Pe.T = 30;
Pe.dt = 1e-3;
Pe.adapt_deadzone = 0;
Pe.adapt_tau = 0;
Pe.bhat_max = Inf;
Re = sim_ppc_case(Pe);
metrics = make_metrics(Re, 30);
save(fullfile(this_dir, 'main_data.mat'), ...
    'Re', 'Pe', 'metrics', 'metrics_theory');
save(fullfile(this_dir, 'main_metrics.mat'), 'metrics', 'metrics_theory');
fprintf('\nEngineering run (tanh eps=0.05, tau=0.06, umax=8)\n');
disp(metrics);

% ---------------------------------------------------------------------
% Figure 2: overall trajectory and position tracking
% ---------------------------------------------------------------------
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18.7 16.5]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'loose', 'Padding', 'compact');
idx = 1:10:numel(Re.t);

ax = nexttile(tl);
plot3(Re.p(idx,1), Re.p(idx,2), -Re.p(idx,3), '-', ...
    'Color', C.main, 'LineWidth', 1.45); hold on;
plot3(Re.pd(idx,1), Re.pd(idx,2), -Re.pd(idx,3), '--', ...
    'Color', C.ref, 'LineWidth', 1.15);
plot3(Re.p(1,1), Re.p(1,2), -Re.p(1,3), 'o', 'MarkerSize', 4.5, ...
    'MarkerFaceColor', 'w', 'MarkerEdgeColor', C.main, ...
    'LineWidth', 0.9, 'HandleVisibility', 'off');
grid on; box off; view(42, 26);
xlabel('x / m'); ylabel('y / m'); zlabel('高度 / m');
title('(a) 三维轨迹');
legend({'实际', '参考'}, 'Location', 'best', 'Box', 'off');

for k = 1:3
    ax = nexttile(tl);
    if k == 1
        sig = Re.p(:,1); ref = Re.pd(:,1); ylx = 'x / m';
        ttl = '(b) x 轴位置';
    elseif k == 2
        sig = Re.p(:,2); ref = Re.pd(:,2); ylx = 'y / m';
        ttl = '(c) y 轴位置';
    else
        sig = -Re.p(:,3); ref = -Re.pd(:,3); ylx = '高度 / m';
        ttl = '(d) 高度';
    end
    plot(Re.t(idx), sig(idx), '-', 'Color', C.main, ...
        'LineWidth', 1.35); hold on;
    plot(Re.t(idx), ref(idx), '--', 'Color', C.ref, ...
        'LineWidth', 1.1);
    grid on; box off; xlim([0 30]);
    if k > 1, xlabel('时间 / s'); end
    ylabel(ylx); title(ttl);
    legend({'实际', '参考'}, 'Location', 'southeast', 'Box', 'off');
    add_zoom_inset(ax, fig, Re.t, sig, ref, 2.0, C);
end
exportgraphics(fig, fullfile(out_dir, 'main_tracking.svg'), ...
    'ContentType', 'vector');
close(fig);

% ---------------------------------------------------------------------
% Figure 3: prescribed performance in full time and zooms
% ---------------------------------------------------------------------
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18.7 16.5]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'loose', 'Padding', 'compact');

ax = nexttile(tl); hold on;
rho = Re.rho(:,1);
fill([Re.t; flipud(Re.t)], [rho; -flipud(rho)], C.shade, ...
    'EdgeColor', 'none', 'FaceAlpha', 0.9, 'HandleVisibility', 'off');
hpx = plot(Re.t, rho, ':', 'Color', C.gray, 'LineWidth', 1.0, ...
    'HandleVisibility', 'off');
plot(Re.t, -rho, ':', 'Color', C.gray, 'LineWidth', 1.0, ...
    'HandleVisibility', 'off');
hE1 = plot(Re.t, Re.e(:,1), '-', 'Color', C.main, 'LineWidth', 1.25);
hE2 = plot(Re.t, Re.e(:,2), '-', 'Color', C.gold, 'LineWidth', 1.25);
hE3 = plot(Re.t, Re.e(:,3), '-', 'Color', C.rust, 'LineWidth', 1.25);
yline(0, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 0.4, ...
    'HandleVisibility', 'off');
xline(15, '--', 'Color', C.gray, 'LineWidth', 0.8, ...
    'HandleVisibility', 'off');
grid on; box off; xlim([0 30]); ylim([-0.11 0.11]);
ylabel('位置误差 / m');
title('(a) 位置误差与预设包络');
% add an invisible handle so that the envelope appears in the legend
hEnv = plot(nan, nan, '--', 'Color', C.gray, 'LineWidth', 1.0);
legend([hE1, hE2, hE3, hEnv], ...
    {'x 轴误差', 'y 轴误差', 'z 轴误差', '预设包络'}, ...
    'Location', 'southeast', 'Box', 'off');
uistack(ax, 'top');

ax = nexttile(tl);
plot(Re.t, Re.xi(:,1), '-', 'Color', C.main, 'LineWidth', 1.2); hold on;
plot(Re.t, Re.xi(:,2), '-', 'Color', C.gold, 'LineWidth', 1.2);
plot(Re.t, Re.xi(:,3), '-', 'Color', C.rust, 'LineWidth', 1.2);
yline(1, ':', 'Color', C.gray, 'LineWidth', 0.9);
yline(-1, ':', 'Color', C.gray, 'LineWidth', 0.9);
grid on; box off; xlim([0 2]); ylim([-1.05 1.05]);
ylabel('归一化误差');
title('(b) 初始阶段（0–2 s）');

nexttile(tl);
plot(Re.t, Re.xi(:,1), '-', 'Color', C.main, 'LineWidth', 1.2); hold on;
plot(Re.t, Re.xi(:,2), '-', 'Color', C.gold, 'LineWidth', 1.2);
plot(Re.t, Re.xi(:,3), '-', 'Color', C.rust, 'LineWidth', 1.2);
xline(15, '--', 'Color', C.gray, 'LineWidth', 0.8);
grid on; box off; xlim([14 17]); ylim([-0.25 0.25]);
xlabel('时间 / s'); ylabel('归一化误差');
title('(c) 15 s 推力效率阶跃附近');

nexttile(tl);
plot(Re.t, abs(Re.xi(:,1)), '-', 'Color', C.main, 'LineWidth', 1.1); hold on;
plot(Re.t, abs(Re.xi(:,2)), '-', 'Color', C.gold, 'LineWidth', 1.1);
plot(Re.t, abs(Re.xi(:,3)), '-', 'Color', C.rust, 'LineWidth', 1.1);
yline(1, ':', 'Color', C.gray, 'LineWidth', 1.0);
for k = 1:3
    [pk, ip] = max(abs(Re.xi(:,k)));
    plot(Re.t(ip), pk, 'o', 'MarkerSize', 4.0, ...
        'MarkerEdgeColor', C.axiscol{k}, 'LineWidth', 0.9, ...
        'HandleVisibility', 'off');
end
xline(15, '--', 'Color', C.gray, 'LineWidth', 0.8);
grid on; box off; xlim([0 30]); ylim([0 1.05]);
xlabel('时间 / s'); ylabel('归一化误差幅值');
title('(d) 全时域归一化误差与边界');
legend({'x', 'y', 'z'}, 'Location', 'northeast', 'Box', 'off');
exportgraphics(fig, fullfile(out_dir, 'main_ppf.svg'), ...
    'ContentType', 'vector');
close(fig);

% ---------------------------------------------------------------------
% Figure 4: control, adaptation, error index and thrust effectiveness
% ---------------------------------------------------------------------
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18.7 15.5]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'loose', 'Padding', 'compact');

nexttile(tl);
stairs(Re.t, Re.u(:,1), '-', 'Color', C.main, 'LineWidth', 1.0); hold on;
stairs(Re.t, Re.u(:,2), '-', 'Color', C.gold, 'LineWidth', 1.0);
stairs(Re.t, Re.u(:,3), '-', 'Color', C.rust, 'LineWidth', 1.0);
yline(8, '--', 'Color', C.gray, 'LineWidth', 0.7, 'HandleVisibility', 'off');
yline(-8, '--', 'Color', C.gray, 'LineWidth', 0.7, 'HandleVisibility', 'off');
xline(15, '--', 'Color', C.gray, 'LineWidth', 0.7, 'HandleVisibility', 'off');
grid on; box off; xlim([0 30]);
ylabel('净加速度 / (m/s²)');
title('(a) 净加速度指令');
legend({'ux', 'uy', 'uz'}, 'Location', 'southeast', 'Box', 'off');

nexttile(tl);
stairs(Re.t, Re.bhat(:,1), '-', 'Color', C.main, 'LineWidth', 1.1); hold on;
stairs(Re.t, Re.bhat(:,2), '-', 'Color', C.gold, 'LineWidth', 1.1);
stairs(Re.t, Re.bhat(:,3), '-', 'Color', C.rust, 'LineWidth', 1.1);
xline(15, '--', 'Color', C.gray, 'LineWidth', 0.7, 'HandleVisibility', 'off');
grid on; box off; xlim([0 30]);
ylabel('自适应参数');
title('(b) 自适应补偿幅值');
legend({'x', 'y', 'z'}, 'Location', 'northwest', 'Box', 'off');

nexttile(tl);
semilogy(Re.t, max(Re.Vperf, 1e-12), '-', 'Color', C.main, 'LineWidth', 1.3);
xline(15, '--', 'Color', C.gray, 'LineWidth', 0.7, 'HandleVisibility', 'off');
grid on; box off; xlim([0 30]); ylim([1e-12 10]);
xlabel('时间 / s'); ylabel('Vp + 0.5||ev||²');
title('(c) 误差相关指标');

nexttile(tl);
stairs(Re.t, Re.gscale, '-', 'Color', C.rust, 'LineWidth', 1.3);
xline(15, '--', 'Color', C.gray, 'LineWidth', 0.7, 'HandleVisibility', 'off');
grid on; box off; xlim([0 30]); ylim([0.6 1.05]);
xlabel('时间 / s'); ylabel('等效推力效率 g(t)');
title('(d) 推力效率 g(t)');
exportgraphics(fig, fullfile(out_dir, 'main_control.svg'), ...
    'ContentType', 'vector');
close(fig);

fprintf('\nSaved main figures to %s\n', out_dir);
end

% ======================================================================
function P = params_main()
P.w = 0.5; P.A = [1.2 0.8 0.4]; P.z0 = -5.0;
P.kp = 2.0; P.kv = 12.0; P.gamma = 1.0; P.eps = 0.05;
P.tau = 0.06; P.umax = 8.0;
P.rho0 = 0.10; P.rho_inf = 0.03; P.lambda = 0.5;
P.p0 = [0.05 -0.03 -4.97];
P.gain_step_t = 15.0; P.gain_step = 0.8;
P.T = 30.0; P.dt = 0.001;
P.use_tanh = true;
P.adapt_deadzone = 0; P.adapt_tau = 0; P.bhat0 = 0; P.bhat_max = Inf;
end

function C = colors()
C.main = [0.11 0.32 0.62];
C.rust = [0.61 0.34 0.24];
C.gold = [0.72 0.55 0.16];
C.ref  = [0.38 0.38 0.38];
C.gray = [0.65 0.65 0.65];
C.shade = [0.93 0.93 0.93];
C.axiscol = {C.main, C.gold, C.rust};
end

function m = make_metrics(R, Twindow)
m = struct();
m.duration = R.t(end);
mask = (R.t >= 5) & (R.t <= Twindow);
m.max_abs_e = max(abs(R.e), [], 1);
m.max_abs_xi = max(abs(R.xi), [], 1);
m.rmse_e = sqrt(mean(R.e(mask,:).^2, 1));
m.max_abs_u = max(abs(R.u), [], 1);
m.final_e = R.e(end,:);
m.final_bhat = R.bhat(end,:);
m.sat_ticks = R.sat_ticks;
m.sat_axis_ticks = R.sat_axis_ticks;
end

function add_zoom_inset(ax, fig, t, sig, ref, tmax, C)
pos = get(ax, 'Position');
insetPos = [pos(1)+0.035*pos(3), pos(2)+0.59*pos(4), ...
            0.27*pos(3), 0.28*pos(4)];
iax = axes('Parent', fig, 'Position', insetPos, 'Color', 'w');
mask = t <= tmax;
plot(iax, t(mask), sig(mask), '-', 'Color', C.main, ...
    'LineWidth', 0.95); hold(iax, 'on');
plot(iax, t(mask), ref(mask), '--', 'Color', C.ref, ...
    'LineWidth', 0.85);
yy = [sig(mask); ref(mask)];
span = max(yy) - min(yy);
if span < 1e-8, span = max(abs(yy)) + 1e-6; end
xlim(iax, [0 tmax]);
ylim(iax, [min(yy)-0.12*span, max(yy)+0.12*span]);
set(iax, 'Box', 'on', 'XTick', [0 tmax], 'YTick', [], ...
    'FontSize', 7, 'XColor', [0.35 0.35 0.35], ...
    'YColor', [0.35 0.35 0.35]);
title(iax, '0–2 s 局部', 'FontSize', 7, 'FontWeight', 'normal');
uistack(iax, 'top');
end

function report_style()
set(0, 'defaultAxesFontName', 'Noto Sans CJK SC');
set(0, 'defaultTextFontName', 'Noto Sans CJK SC');
set(0, 'defaultAxesFontSize', 9.5);
set(0, 'defaultLineLineWidth', 1.4);
set(0, 'defaultTextInterpreter', 'none');
set(0, 'defaultAxesTickLabelInterpreter', 'none');
end
