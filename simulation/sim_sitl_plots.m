function sim_sitl_plots()
% SITL (PX4 + Gazebo + ROS 2 + MicroXRCEAgent) data analysis.
% Reads the CSV logs produced by quad_ppc/ppc_node.py and exports SVG figures.
% Nominal runs are compared on a common 0--20 s interval; fault runs on the
% full 0--30 s interval.
report_style_local();
this_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(this_dir, '..', 'figures');
data_dir = fullfile(this_dir, '..', 'sitl', 'data');
if ~isfolder(data_dir), data_dir = '/tmp/quad_ppc'; end
if ~isfolder(out_dir), mkdir(out_dir); end
C = colors_();

runs = {'ppc_nominal','pid_nominal','ppc_gain_ramp','pid_gain_ramp'};
D = struct();
for i = 1:numel(runs)
    D.(runs{i}) = load_run(fullfile(data_dir, [runs{i} '.csv']));
end

% ---------------- nominal comparison: common 0--20 s window ----------------
fig = figure('Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 18.7 7.4]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'loose', 'Padding', 'compact');
A = D.ppc_nominal; B = D.pid_nominal;
maskA = A.t <= 20; maskB = B.t <= 20;
labels = {'x', 'y', '高度'};
for k = 1:3
    ax = nexttile(tl);
    if k == 3
        plot(A.t(maskA), -A.p(maskA,3), '-', 'Color', C.main, ...
            'LineWidth', 1.2); hold on;
        plot(B.t(maskB), -B.p(maskB,3), '--', 'Color', C.pid, ...
            'LineWidth', 1.1);
        plot(A.t(maskA), -A.pd(maskA,3), ':', 'Color', C.ref, ...
            'LineWidth', 1.0);
        ylabel('高度 / m');
    else
        x0 = A.p(1,k); y0 = B.p(1,k);
        plot(A.t(maskA), A.p(maskA,k)-x0, '-', 'Color', C.main, ...
            'LineWidth', 1.2); hold on;
        plot(B.t(maskB), B.p(maskB,k)-y0, '--', 'Color', C.pid, ...
            'LineWidth', 1.1);
        plot(A.t(maskA), A.pd(maskA,k)-x0, ':', 'Color', C.ref, ...
            'LineWidth', 1.0);
        ylabel([labels{k} ' / m']);
    end
    grid on; box off; xlim([0 20]); xlabel('时间 / s');
    title(sprintf('(%c) %s', 'a'+k-1, labels{k}));
    if k == 1
        legend({'Proposed', 'PID baseline', 'Reference'}, ...
            'Location', 'southeast', 'Box', 'off');
    end
end
exportgraphics(fig, fullfile(out_dir,'sitl_nominal.svg'), ...
    'ContentType', 'vector');
close(fig);

% ---------------- fault case: 20% thrust-command scaling ----------------
fig = figure('Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 18.7 16.5]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'loose', 'Padding', 'compact');
A = D.ppc_gain_ramp; B = D.pid_gain_ramp;

ax = nexttile(tl);
plot(A.t, -A.p(:,3), '-', 'Color', C.main, 'LineWidth', 1.2); hold on;
plot(B.t, -B.p(:,3), '--', 'Color', C.pid, 'LineWidth', 1.1);
plot(A.t, -A.pd(:,3), ':', 'Color', C.ref, 'LineWidth', 1.0);
xline(18, '--', 'Color', C.gray, 'LineWidth', 0.7, ...
    'HandleVisibility', 'off');
grid on; box off; xlim([0 30]);
ylabel('高度 / m');
title('(a) 高度');
legend({'Proposed', 'PID baseline', 'Reference'}, ...
    'Location', 'southeast', 'Box', 'off');

ax = nexttile(tl);
plot(A.t, A.e(:,3), '-', 'Color', C.main, 'LineWidth', 1.2); hold on;
plot(B.t, B.e(:,3), '--', 'Color', C.pid, 'LineWidth', 1.1);
plot(A.t, A.rho(:,3), ':', 'Color', C.gray, ...
    'LineWidth', 0.9, 'HandleVisibility', 'off');
plot(A.t, -A.rho(:,3), ':', 'Color', C.gray, ...
    'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(18, '--', 'Color', C.gray, 'LineWidth', 0.7, ...
    'HandleVisibility', 'off');
grid on; box off; xlim([0 30]);
ylabel('e_z / m');
title('(b) 高度误差与预设包络');

nexttile(tl);
plot(A.t, A.xi(:,3), '-', 'Color', C.main, 'LineWidth', 1.2); hold on;
plot(B.t, B.xi(:,3), '--', 'Color', C.pid, 'LineWidth', 1.1);
yline(1, ':', 'Color', C.gray, 'LineWidth', 0.9);
yline(-1, ':', 'Color', C.gray, 'LineWidth', 0.9);
xline(18, '--', 'Color', C.gray, 'LineWidth', 0.7, ...
    'HandleVisibility', 'off');
grid on; box off; xlim([0 30]); ylim([-0.4 2.1]);
xlabel('时间 / s'); ylabel('归一化误差 ξz');
title('(c) 归一化高度误差');

ax = nexttile(tl);
yyaxis left;
plot(A.t, A.bhat(:,3), '-', 'Color', C.main, 'LineWidth', 1.2); hold on;
yline(3, ':', 'Color', C.gray, 'LineWidth', 1.0);
ylim([0 3.4]); yticks([0 1 2 3]); ylabel('自适应补偿幅值');
ax.YAxis(1).Color = C.main;
yyaxis right;
plot(A.t, A.g, '-.', 'Color', C.ref, 'LineWidth', 1.1);
ylim([0.6 1.05]); ylabel('缩放系数 g(t)');
ax.YAxis(2).Color = C.ref;
xline(18, '--', 'Color', C.gray, 'LineWidth', 0.7, ...
    'HandleVisibility', 'off');
grid on; box off; xlim([0 30]);
xlabel('时间 / s');
title('(d) 自适应参数与推力缩放');
legend({'Proposed：bz', '投影上限', 'g(t)'}, ...
    'Location', 'northwest', 'Box', 'off');
exportgraphics(fig, fullfile(out_dir,'sitl_fault.svg'), ...
    'ContentType', 'vector');
close(fig);

% ---------------- consistent metrics table ----------------
fprintf('\nSITL metrics (common windows)\n');
fprintf('%-16s %10s %10s %12s %10s %10s\n', ...
    'run','max|xi|','max|e|','max-axis RMSE','final e','max|u|');
SITL = struct([]);
for i = 1:numel(runs)
    R = D.(runs{i});
    if i <= 2
        win = 20;
    else
        win = 30;
    end
    m = (R.t <= win);
    maxxi = max(max(abs(R.xi(m,:))));
    maxe = max(max(abs(R.e(m,:))));
    rmse = sqrt(mean(R.e(m,:).^2, 1));
    finalmax = max(abs(R.e(find(m,1,'last'),:)));
    maxu = max(max(abs(R.u(m,:))));
    fprintf('%-16s %10.3f %10.3f %12.4f %10.3f %10.3f\n', ...
        runs{i}, maxxi, maxe, max(rmse), finalmax, maxu);
    SITL(i).run = runs{i};
    SITL(i).window = win;
    SITL(i).max_abs_xi = maxxi;
    SITL(i).max_abs_e = maxe;
    SITL(i).rmse = rmse;
    SITL(i).max_axis_rmse = max(rmse);
    SITL(i).final_max_e = finalmax;
    SITL(i).max_abs_u = maxu;
end
save(fullfile(this_dir,'sitl_metrics.mat'), 'SITL');
end

% ======================================================================
function R = load_run(file)
T = readtable(file, 'VariableNamingRule','preserve');
R.raw = T;
R.phase = T.phase;
mask = strcmp(T.phase,'RUN');
T = T(mask,:);
R.t = T.t_run_s;
R.p = [T.x, T.y, T.z];
R.v = [T.vx, T.vy, T.vz];
R.pd = [T.ref_x, T.ref_y, T.ref_z];
R.e = [T.ex, T.ey, T.ez];
R.rho = [T.rho_x, T.rho_y, T.rho_z];
R.xi = [T.xi_x, T.xi_y, T.xi_z];
R.u = [T.ux, T.uy, T.uz];
R.g = T.gain_scale;
R.bhat = [T.bhat_x, T.bhat_y, T.bhat_z];
end

function C = colors_()
C.main = [0.11 0.32 0.62];
C.pid = [0.88 0.48 0.08];
C.ref = [0.38 0.38 0.38];
C.gray = [0.65 0.65 0.65];
C.rust = [0.61 0.34 0.24];
end

function report_style_local()
set(0,'defaultAxesFontName','Noto Sans CJK SC');
set(0,'defaultTextFontName','Noto Sans CJK SC');
set(0,'defaultAxesFontSize',9.5);
set(0,'defaultLineLineWidth',1.4);
set(0,'defaultTextInterpreter','none');
set(0,'defaultAxesTickLabelInterpreter','none');
end
