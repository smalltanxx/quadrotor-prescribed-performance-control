function R = sim_ppc_case(P)
%SIM_PPC_CASE Simulate one prescribed-performance/adaptive control case.
%   P fields control the plant, performance envelope and engineering
%   realization.  The reduced model and the ideal-sign option are kept
%   deliberately separate so that the theorem and the implementation can be
%   analysed without mixing their assumptions.
%
%   Required fields: w,A,z0,kp,kv,gamma,eps,tau,umax,rho0,rho_inf,lambda,
%   p0,gain_step_t,gain_step,T,dt,use_tanh.  Optional engineering fields:
%   adapt_deadzone,adapt_tau,bhat0,bhat_max.

N = round(P.T/P.dt);
t = (0:N)'*P.dt;
z = zeros(N+1,3); p = z; v = z; a = z;
pd = z; vref = z; aref = z; e = z; rho = z; xi = z;
vd = z; ev = z; u = z; bhat = z; gscale = ones(N+1,1);
Vp = zeros(N+1,1); Vv = zeros(N+1,1); Vperf = zeros(N+1,1);
p(1,:) = P.p0; v(1,:) = 0; a(1,:) = 0;
bh = repmat(P.bhat0,1,3);
evf = zeros(1,3);
sat_ticks = 0; sat_axis_ticks = 0;

for k = 1:N
    tk = t(k);
    [pd(k,:),vref(k,:),aref(k,:)] = ref(tk,P);
    [rho(k,:),drho,ddrho] = ppf(tk,P);
    e(k,:) = p(k,:) - pd(k,:);
    xi(k,:) = e(k,:)./rho(k,:);
    [b,bp] = barrier(xi(k,:));
    vr = vref(k,:) + xi(k,:).*drho;
    vd(k,:) = vr - P.kp*b;
    xidot = (v(k,:) - vr)./rho(k,:);
    vrdot = aref(k,:) + xidot.*drho + xi(k,:).*ddrho;
    vddot = vrdot - P.kp*bp.*xidot;
    ev(k,:) = v(k,:) - vd(k,:);
    if P.use_tanh
        nl = tanh(ev(k,:)/P.eps);
    else
        nl = sign(ev(k,:));
    end
    uraw = vddot - P.kv*ev(k,:) - nl.*bh;
    sat_ticks = sat_ticks + any(abs(uraw) > P.umax + 1e-12);
    sat_axis_ticks = sat_axis_ticks + sum(abs(uraw) > P.umax + 1e-12);
    u(k,:) = max(min(uraw, P.umax), -P.umax);
    bhat(k,:) = bh;

    if tk >= P.gain_step_t
        gs = P.gain_step;
    else
        gs = 1.0;
    end
    gscale(k) = gs;
    Tvec = u(k,:) - [0 0 9.81];
    Tactual = gs*Tvec;
    acmd = Tactual + [0 0 9.81];
    d = [0.25 -0.15 0.05] + ...
        [0.2*sin(0.9*tk), 0.15*cos(1.3*tk), 0.1*sin(0.5*tk)];
    if P.tau > 0
        a(k+1,:) = a(k,:) + P.dt*(-a(k,:) + acmd)/P.tau;
    else
        a(k+1,:) = acmd;
    end
    v(k+1,:) = v(k,:) + P.dt*(a(k+1,:) + d);
    p(k+1,:) = p(k,:) + P.dt*v(k+1,:);

    if P.adapt_tau > 0
        evf = evf + P.dt*(ev(k,:) - evf)/P.adapt_tau;
    else
        evf = ev(k,:);
    end
    growth = max(abs(evf) - P.adapt_deadzone, 0);
    bh = bh + P.dt*P.gamma*growth;
    bh = max(0, min(bh, P.bhat_max));
    Vp(k) = sum(-0.5*log(1 - xi(k,:).^2));
    Vv(k) = 0.5*sum(ev(k,:).^2);
    Vperf(k) = Vp(k) + Vv(k);
end

[pd(N+1,:),vref(N+1,:),aref(N+1,:)] = ref(t(N+1),P);
[rho(N+1,:),~,~] = ppf(t(N+1),P);
e(N+1,:) = p(N+1,:) - pd(N+1,:);
xi(N+1,:) = e(N+1,:)./rho(N+1,:);
bhat(N+1,:) = bh;
gscale(N+1) = gscale(N);
u(N+1,:) = u(N,:);
ev(N+1,:) = ev(N,:);
Vp(N+1) = sum(-0.5*log(1 - xi(N+1,:).^2));
Vv(N+1) = 0.5*sum(ev(N,:).^2);
Vperf(N+1) = Vp(N+1) + Vv(N+1);

R.t = t; R.p = p; R.v = v; R.a = a; R.pd = pd; R.vref = vref;
R.aref = aref; R.e = e; R.rho = rho; R.xi = xi; R.vd = vd; R.ev = ev;
R.u = u; R.bhat = bhat; R.gscale = gscale; R.Vp = Vp; R.Vv = Vv;
R.Vperf = Vperf; R.sat_ticks = sat_ticks; R.sat_axis_ticks = sat_axis_ticks;
end

function [pd,pdot,pddot] = ref(t,P)
w = P.w; A = P.A;
pd = [A(1)/2*(1-cos(w*t)), ...
      A(2)/2*(1-cos(2*w*t)), ...
      P.z0 + A(3)/2*(1-cos(w*t))];
pdot = [A(1)*w/2*sin(w*t), ...
        A(2)*w*sin(2*w*t), ...
        A(3)*w/2*sin(w*t)];
pddot = [A(1)*w^2/2*cos(w*t), ...
         2*A(2)*w^2*cos(2*w*t), ...
         A(3)*w^2/2*cos(w*t)];
end

function [rho,drho,ddrho] = ppf(t,P)
rho = P.rho_inf + (P.rho0-P.rho_inf)*exp(-P.lambda*t);
drho = -P.lambda*(P.rho0-P.rho_inf)*exp(-P.lambda*t);
ddrho = P.lambda^2*(P.rho0-P.rho_inf)*exp(-P.lambda*t);
end

function [b,bp] = barrier(xi)
b = xi./(1-xi.^2);
bp = (1+xi.^2)./(1-xi.^2).^2;
end
