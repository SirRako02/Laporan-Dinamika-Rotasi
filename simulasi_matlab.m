% Simulasi MATLAB: RK4 buatan sendiri dan ode45 (pembanding bawaan).
clear; clc;
parameter_propeller;

f = @(y) (Kt*(V - Ke*y)/R - Kt*I0 - kQ*y.^2)/Itot;   % dw/dt

n = round(Tend/dt);
t = (0:n)'*dt;
w_rk4 = zeros(n+1, 1);
for k = 1:n
    y  = w_rk4(k);
    k1 = f(y);
    k2 = f(y + 0.5*dt*k1);
    k3 = f(y + 0.5*dt*k2);
    k4 = f(y + dt*k3);
    w_rk4(k+1) = y + dt*(k1 + 2*k2 + 2*k3 + k4)/6;
end

opsi = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
[~, w_ode45] = ode45(@(tt, y) f(y), t, 0, opsi);

% Pembanding: hasil Python (jalankan simulasi.py lebih dulu)
py = dlmread('data/python_baseline.dat', ' ', 1, 0);
w_py = py(:,4);

fid = fopen('data/matlab_baseline.dat', 'w');
fprintf(fid, '# t w_rk4 w_ode45 selisih_rk4 selisih_ode45\n');
fprintf(fid, '%.17e %.17e %.17e %.17e %.17e\n', ...
        [t, w_rk4, w_ode45, w_rk4 - w_py, w_ode45 - w_py]');
fclose(fid);

p = struct('kT', kT, 'kQ', kQ, 'V', V, 'Ke', Ke, 'R', R, 'I', Itot);
if exist('OCTAVE_VERSION', 'builtin')
    perangkat = ['GNU Octave ' OCTAVE_VERSION];
else
    perangkat = ['MATLAB R' version('-release')];
end
fid = fopen('data/hasil_matlab.tex', 'w');
fprintf(fid, '\\newcommand{\\mlNama}{%s}\n', perangkat);
tulis_hasil(fid, 'ml',  t, w_rk4,   w_py, 0.95*w_ss, p);
tulis_hasil(fid, 'ode', t, w_ode45, w_py, 0.95*w_ss, p);
fclose(fid);

figure; plot(t, w_rk4*60/(2*pi), t, w_ode45*60/(2*pi), '--'); grid on;
xlabel('Waktu (s)'); ylabel('Putaran (rpm)');
legend('RK4', 'ode45', 'Location', 'southeast');
title('Respons putar-naik propeller (MATLAB)');
