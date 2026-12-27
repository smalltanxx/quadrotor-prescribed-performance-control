function sim_scalar_methods()
% Scalar comparison of uncertainty compensation strategies: robust damping
% (Young/UUB), parameter absorption, and adaptive bound compensation, under
% constant and time-varying gain.  It also generates the finite-time case.

report_style_local();
this_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(this_dir, '..', 'figures');
if ~isfolder(out_dir), mkdir(out_dir); end

% Shared basis / weights
c = [-1 0 1]; sigw = 0.75;
psi = @(x) exp(-(x-c).^2/(2*sigw^2));
w = [0.65; -0.45; 0.55];
eps0 = 0.16;
k = 2.0;
x0 = 1.25;

% ---------------- (a) constant g = 1.6 ----------------
g0 = 1.6;
T = 20.0;
% robust (no adaptation, Young damping)
[tR,xR,uR] = sim_robust(g0,k,w,eps0,x0,T,0.001);
% parameter absorption (problem 2)
[tP,xP,uP,Ah,bh] = sim_param(g0,k,w,eps0,x0,T,0.001,psi);
% adaptive bound with sign (problem 3)
[tB,xB,uB,ah,bh2] = sim_bound_const(g0,k,w,eps0,x0,T,0.0002,psi);

% ---------------- (b) time-varying g(t) ----------------
gfun = @(t) 1.4 + 0.35*sin(0.6*t);
epsfun = @(t) 0.14*sin(0.9*t) + 0.07*cos(2.0*t);
[tP2,xP2,uP2] = sim_param_tv(gfun,epsfun,k,w,x0,22.0,0.0005,psi);
[tB2,xB2,uB2,ah2,bh3] = sim_bound_tv(gfun,epsfun,k,w,x0,22.0,0.0002,psi);

fig = figure('Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 18.7 16.5]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'loose', 'Padding', 'compact');
cMain = [0.11 0.32 0.62];
cGold = [0.72 0.55 0.16];
cGray = [0.55 0.58 0.60];

ax = nexttile(tl);
semilogy(tR, max(abs(xR), 1e-16), '-', 'Color', cGray, ...
    'LineWidth', 1.2); hold on;
semilogy(tP, max(abs(xP), 1e-16), '--', 'Color', cGold, ...
    'LineWidth', 1.2);
semilogy(tB, max(abs(xB), 1e-16), '-', 'Color', cMain, ...
    'LineWidth', 1.2);
grid on; box off; xlim([0 30]); ylim([1e-16 2]);
set(gca, 'YTick', [1e-15 1e-10 1e-5 1], ...
    'YTickLabel', {'10^{-15}','10^{-10}','10^{-5}','10^{0}'}, ...
    'TickLabelInterpreter', 'tex');
ylabel('|x(t)|');
title('(a) 常值增益 g=1.6（对数坐标）');
text(20.4, 3.4e-2, '鲁棒阻尼补偿', 'Color', cGray, 'FontSize', 7.5);
text(20.4, 3.0e-3, '自适应扰动补偿', 'Color', cMain, 'FontSize', 7.5);
text(20.4, 2.0e-15, '参数吸收自适应', 'Color', cGold, 'FontSize', 7.5);

nexttile(tl);
plot(tR, abs(xR), '-', 'Color', cGray, 'LineWidth', 1.2); hold on;
plot(tP, abs(xP), '--', 'Color', cGold, 'LineWidth', 1.2);
plot(tB, abs(xB), '-', 'Color', cMain, 'LineWidth', 1.2);
grid on; box off; xlim([10 20]); ylim([0 0.04]);
ylabel('|x(t)|');
title('(b) 常值增益：10–20 s 线性放大');

nexttile(tl);
semilogy(tP2, max(abs(xP2), 1e-16), '--', 'Color', cGold, ...
    'LineWidth', 1.2); hold on;
semilogy(tB2, max(abs(xB2), 1e-16), '-', 'Color', cMain, ...
    'LineWidth', 1.2);
grid on; box off; xlim([0 32]); ylim([1e-16 2]);
set(gca, 'YTick', [1e-15 1e-10 1e-5 1], ...
    'YTickLabel', {'10^{-15}','10^{-10}','10^{-5}','10^{0}'}, ...
    'TickLabelInterpreter', 'tex');
xlabel('时间 / s'); ylabel('|x(t)|');
title('(c) 时变增益 g(t)（对数坐标）');
text(22.4, 5.0e-2, '参数吸收自适应', 'Color', cGold, 'FontSize', 7.5);
text(22.4, 3.0e-3, '自适应扰动补偿', 'Color', cMain, 'FontSize', 7.5);

nexttile(tl);
plot(tP2, abs(xP2), '--', 'Color', cGold, 'LineWidth', 1.2); hold on;
plot(tB2, abs(xB2), '-', 'Color', cMain, 'LineWidth', 1.2);
grid on; box off; xlim([12 22]); ylim([0 0.06]);
xlabel('时间 / s'); ylabel('|x(t)|');
title('(d) 时变增益：12–22 s 线性放大');
exportgraphics(fig, fullfile(out_dir,'scalar_adaptive.svg'), ...
    'ContentType', 'vector');
close(fig);

fprintf('constant g: final |x| robust %.3e, param %.3e, bound %.3e\n', ...
    abs(xR(end)), abs(xP(end)), abs(xB(end)));
fprintf('time-varying: final |x| param %.3e, bound %.3e\n', ...
    abs(xP2(end)), abs(xB2(end)));

% ---------------- finite-time (problem 4) ----------------
k4 = 1.0; r4 = 0.5; sig4 = 1.0; dbar = 0.35; eta = 0.5;
d4 = @(t) 0.35*sin(2*t);
gamma4 = (1+r4)/2;
rho4 = 0.5*(dbar^2/(4*sig4*eta*k4))^(2/(1+r4));
R4 = sqrt(2*rho4);
u4 = @(x) -k4*abs(x).^r4.*sign(x) - sig4*x;

T4 = 10.0; dt4 = 0.0005;
[t4a,x4a] = sim_ft(u4, d4, x0, T4, dt4);
[t4b,x4b] = sim_ft(u4, @(t) 0, x0, T4, dt4);

fig = figure('Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 18.7 7.6]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'loose', 'Padding', 'compact');
nexttile(tl);
plot(t4a, x4a, '-', 'Color', [0.61 0.34 0.24], 'LineWidth', 1.3); hold on;
yline(R4, ':', 'Color', [0.55 0.58 0.60], 'LineWidth', 0.9);
yline(-R4, ':', 'Color', [0.55 0.58 0.60], 'LineWidth', 0.9);
grid on; box off; xlim([0 T4]); ylim([-1.7 1.7]);
xlabel('时间 / s'); ylabel('状态 x(t)');
title('(a) 有扰动：进入残差集合');
legend({'x(t)', '±残差界'}, 'Location', 'northeast', 'Box', 'off');
nexttile(tl);
plot(t4b, x4b, '-', 'Color', [0.11 0.32 0.62], 'LineWidth', 1.3);
grid on; box off; xlim([0 T4]); ylim([-1.7 1.7]);
xlabel('时间 / s'); ylabel('状态 x(t)');
title('(b) 无扰动：有限时间收敛');
exportgraphics(fig, fullfile(out_dir,'scalar_finite_time.svg'), 'ContentType','vector');
close(fig);
fprintf('finite-time: R_th = %.4f, max |x| tail d!=0 = %.3e, final d=0 = %.3e\n', ...
    R4, max(abs(x4a(t4a>5))), abs(x4b(end)));
end

% ======================================================================
function report_style_local()
set(0,'defaultAxesFontName','Noto Sans CJK SC');
set(0,'defaultTextFontName','Noto Sans CJK SC');
set(0,'defaultAxesFontSize',9.5);
set(0,'defaultLineLineWidth',1.4);
set(0,'defaultTextInterpreter','none');
set(0,'defaultAxesTickLabelInterpreter','none');
end

function [t,x,u] = sim_robust(g,k,w,eps0,x0,T,dt)
N = round(T/dt); t = (0:N)'*dt; x = zeros(N+1,1); u = zeros(N+1,1);
x(1) = x0;
c = [-1 0 1]; sigw = 0.75;
sigma1 = 0.5; sigma2 = 1.0;
for i = 1:N
    xi = x(i);
    p = exp(-(xi-c).^2/(2*sigw^2)); p = p(:);
    u(i) = -k*xi - sigma1*xi*sum(p.^2) - sigma2*xi;
    x(i+1) = xi + dt*(g*u(i) + w'*p + eps0);
end
u(end) = u(end-1);
end

function [t,x,u,Ah,bh] = sim_param(g,k,w,eps0,x0,T,dt,psi)
N = round(T/dt); t = (0:N)'*dt; x = zeros(N+1,1); u = zeros(N+1,1);
Ah = zeros(N+1,3); bh = zeros(N+1,1);
x(1) = x0;
A = w/g; b = eps0/g;
a1 = zeros(1,3); b1 = 0;
for i = 1:N
    xi = x(i); p = psi(xi); p = p(:);
    u(i) = -k*xi - a1*p - b1;
    x(i+1) = xi + dt*(g*u(i) + w'*p + eps0);
    a1 = a1 + dt*xi*p';
    b1 = b1 + dt*xi;
    Ah(i+1,:) = a1; bh(i+1) = b1;
end
Ah(1,:) = 0; bh(1) = 0;
u(end) = u(end-1);
end

function [t,x,u,ah,bh] = sim_bound_const(g,k,w,eps0,x0,T,dt,psi)
N = round(T/dt); t = (0:N)'*dt; x = zeros(N+1,1); u = zeros(N+1,1);
ah = zeros(N+1,1); bh = zeros(N+1,1);
x(1) = x0;
a1 = 0; b1 = 0;
for i = 1:N
    xi = x(i); p = psi(xi); p = p(:); phi = norm(p);
    u(i) = -k*xi - tanh(xi/0.02)*a1*phi - tanh(xi/0.02)*b1;
    x(i+1) = xi + dt*(g*u(i) + w'*p + eps0);
    a1 = a1 + dt*max(abs(xi)-0.005,0)*phi;
    b1 = b1 + dt*max(abs(xi)-0.005,0);
    ah(i+1) = a1; bh(i+1) = b1;
end
u(end) = u(end-1);
end

function [t,x,u] = sim_param_tv(gfun,epsfun,k,w,x0,T,dt,psi)
N = round(T/dt); t = (0:N)'*dt; x = zeros(N+1,1); u = zeros(N+1,1);
x(1) = x0; a1 = zeros(1,3); b1 = 0;
for i = 1:N
    xi = x(i); p = psi(xi); p = p(:);
    u(i) = -k*xi - a1*p - b1;
    x(i+1) = xi + dt*(gfun(t(i))*u(i) + w'*p + epsfun(t(i)));
    a1 = a1 + dt*xi*p';
    b1 = b1 + dt*xi;
end
u(end) = u(end-1);
end

function [t,x,u,ah,bh] = sim_bound_tv(gfun,epsfun,k,w,x0,T,dt,psi)
N = round(T/dt); t = (0:N)'*dt; x = zeros(N+1,1); u = zeros(N+1,1);
ah = zeros(N+1,1); bh = zeros(N+1,1);
x(1) = x0; a1 = 0; b1 = 0;
for i = 1:N
    xi = x(i); p = psi(xi); p = p(:); phi = norm(p);
    u(i) = -k*xi - tanh(xi/0.02)*a1*phi - tanh(xi/0.02)*b1;
    x(i+1) = xi + dt*(gfun(t(i))*u(i) + w'*p + epsfun(t(i)));
    a1 = a1 + dt*max(abs(xi)-0.005,0)*phi;
    b1 = b1 + dt*max(abs(xi)-0.005,0);
    ah(i+1) = a1; bh(i+1) = b1;
end
u(end) = u(end-1);
end

function [t,x] = sim_ft(u_fun,d_fun,x0,T,dt)
N = round(T/dt); t = (0:N)'*dt; x = zeros(N+1,1); x(1) = x0;
for i = 1:N
    xi = x(i);
    x(i+1) = xi + dt*(u_fun(xi) + d_fun(t(i)));
end
end
