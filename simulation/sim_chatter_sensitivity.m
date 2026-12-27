function sim_chatter_sensitivity()
% Boundary-layer, sampling-period and adaptation-filter diagnostics for the
% engineering realization.  The ideal theorem setting is handled separately
% in sim_main_ppc.m.
report_style_local();
this_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(this_dir, '..', 'figures');
if ~isfolder(out_dir), mkdir(out_dir); end

P = base_params();
cases = {};
Q = P; Q.eps = 0.02; Q.dt = 1e-3; Q.adapt_deadzone = 0; Q.adapt_tau = 0;
Q.label = 'eps0.02'; cases{end+1} = Q;
Q = P; Q.eps = 0.05; Q.dt = 1e-3; Q.adapt_deadzone = 0; Q.adapt_tau = 0;
Q.label = 'eps0.05'; cases{end+1} = Q;
Q = P; Q.eps = 0.10; Q.dt = 1e-3; Q.adapt_deadzone = 0; Q.adapt_tau = 0;
Q.label = 'eps0.10'; cases{end+1} = Q;
Q = P; Q.eps = 0.02; Q.dt = 5e-4; Q.adapt_deadzone = 0; Q.adapt_tau = 0;
Q.label = 'eps0.02_dt0.5ms'; cases{end+1} = Q;
Q = P; Q.eps = 0.02; Q.dt = 1e-3; Q.adapt_deadzone = 0.005; Q.adapt_tau = 0.05;
Q.label = 'eps0.02_filter'; cases{end+1} = Q;

M = struct([]);
R = cell(1, numel(cases));
fprintf('\nBoundary-layer diagnostics\n');
fprintf('%-20s %8s %10s %9s %7s %8s %12s\n', ...
    'case', 'max|xi|', 'RMSE_e', 'RMS_ux', 'ZC', 'max|u|', 'sat_ticks');
for j = 1:numel(cases)
    Q = cases{j};
    R{j} = sim_ppc_case(Q);
    m = metrics_of(R{j});
    M(j).label = Q.label;
    M(j).max_abs_xi = m.max_abs_xi;
    M(j).rmse_e = m.rmse_e;
    M(j).rms_ux = m.rms_ux;
    M(j).zc_ux = m.zc_ux;
    M(j).max_abs_u = m.max_abs_u;
    M(j).sat_ticks = m.sat_ticks;
    fprintf('%-20s %8.4f %10.2e %9.3f %7d %8.2f %12d\n', ...
        Q.label, m.max_abs_xi, m.rmse_e, m.rms_ux, m.zc_ux, ...
        m.max_abs_u, m.sat_ticks);
end
save(fullfile(this_dir, 'chatter_metrics.mat'), 'M', 'P');

% select the runs plotted in the diagnostic figure
iOld = find(cellfun(@(x) strcmp(x.label, 'eps0.02'), cases), 1);
iNew = find(cellfun(@(x) strcmp(x.label, 'eps0.05'), cases), 1);
Ro = R{iOld}; Rn = R{iNew};
C = colors_();

fig = figure('Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 18.7 8.4]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'loose', 'Padding', 'compact');

ax = nexttile(tl);
plot(Rn.t, Rn.u(:,1), '-', 'Color', C.main, 'LineWidth', 0.9); hold on;
plot(Rn.t, Rn.u(:,2), '-', 'Color', C.gold, 'LineWidth', 0.9);
plot(Rn.t, Rn.u(:,3), '-', 'Color', C.rust, 'LineWidth', 0.9);
yline(8, '--', 'Color', C.gray, 'LineWidth', 0.6, 'HandleVisibility', 'off');
yline(-8, '--', 'Color', C.gray, 'LineWidth', 0.6, 'HandleVisibility', 'off');
grid on; box off; xlim([0 0.2]); ylim([-9 9]);
xlabel('时间 / s'); ylabel('净加速度 / (m/s²)');
title('(a) 初始瞬态（0–0.2 s）');

nexttile(tl);
plot(Ro.t, Ro.u(:,1), '-', 'Color', C.rust, 'LineWidth', 0.85);
grid on; box off; xlim([24 27]); ylim([-5 5]);
xlabel('时间 / s'); ylabel('ux / (m/s²)');
title(sprintf('(b) ε=0.02（RMS %.2f）', ... 
    sqrt(mean(Ro.u(Ro.t>=20 & Ro.t<=30,1).^2))));

nexttile(tl);
plot(Rn.t, Rn.u(:,1), '-', 'Color', C.main, 'LineWidth', 0.85);
grid on; box off; xlim([24 27]); ylim([-5 5]);
xlabel('时间 / s'); ylabel('ux / (m/s²)');
title(sprintf('(c) ε=0.05（RMS %.2f）', ...
    sqrt(mean(Rn.u(Rn.t>=20 & Rn.t<=30,1).^2))));
exportgraphics(fig, fullfile(out_dir, 'main_chatter.svg'), ...
    'ContentType', 'vector');
close(fig);

fprintf('Saved chatter diagnostic figure to %s\n', out_dir);
end

% ======================================================================
function P = base_params()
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

function C = colors_()
C.main = [0.11 0.32 0.62];
C.rust = [0.61 0.34 0.24];
C.gold = [0.72 0.55 0.16];
C.gray = [0.65 0.65 0.65];
end

function m = metrics_of(R)
m = struct();
m.max_abs_xi = max(abs(R.xi(:)));
mask5 = R.t >= 5;
m.rmse_e = max(sqrt(mean(R.e(mask5,:).^2, 1)));
mask20 = R.t >= 20;
m.rms_ux = sqrt(mean(R.u(mask20,1).^2));
u = R.u(mask20,1);
m.zc_ux = sum(diff(sign(u)) ~= 0);
m.max_abs_u = max(abs(R.u(:)));
m.sat_ticks = R.sat_ticks;
end

function report_style_local()
set(0, 'defaultAxesFontName', 'Noto Sans CJK SC');
set(0, 'defaultTextFontName', 'Noto Sans CJK SC');
set(0, 'defaultAxesFontSize', 9.5);
set(0, 'defaultLineLineWidth', 1.4);
set(0, 'defaultTextInterpreter', 'none');
set(0, 'defaultAxesTickLabelInterpreter', 'none');
end
