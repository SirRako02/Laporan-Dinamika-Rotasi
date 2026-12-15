% Parameter bersama untuk MATLAB dan Simulink (harus sama dengan simulasi.py)
G = 9.81;  RHO = 1.204;            % gravitasi, massa jenis udara
D_PROP = 0.254;  M_PROP = 0.013;   % propeller T1045: diameter (m), massa (kg)
M_BELL = 0.025;  R_BELL = 0.0125;  % rotor luar motor (asumsi)
KV = 920;  Ke = 60/(2*pi*KV);  Kt = Ke;   % konstanta motor (SI)
I0 = 0.8;                          % arus tanpa beban (A)
V_UJI = 16;  V = 11.1;             % tegangan uji dan kasus dasar (V)
Tend = 1.0;  dt = 0.001;           % lama simulasi dan langkah waktu (s)

% Data uji: throttle[%], thrust[g], torsi[N m], arus[A], rpm
uji = [ 30  210 0.03  1.44 4042;  35  259 0.04  1.87 4469;
        40  309 0.05  2.29 4855;  45  373 0.05  2.86 5301;
        50  447 0.06  3.60 5780;  55  536 0.08  4.53 6298;
        60  628 0.09  5.61 6800;  65  729 0.10  6.78 7281;
        70  814 0.11  7.92 7679;  75  906 0.12  9.20 8096;
        80  993 0.14 10.59 8468;  85 1087 0.15 12.11 8867;
        90 1191 0.16 13.81 9257;  95 1289 0.18 15.68 9675;
       100 1332 0.18 16.37 9857];

% Identifikasi parameter (kuadrat terkecil)
w_uji = uji(:,5)*2*pi/60;
T_uji = uji(:,2)/1000*G;
Q_uji = uji(:,3);
kT = sum(T_uji.*w_uji.^2)/sum(w_uji.^4);
kQ = sum(Q_uji.*w_uji.^2)/sum(w_uji.^4);
R  = (V_UJI - Ke*w_uji(end))/(I0 + kQ*w_uji(end)^2/Kt);

% Momen inersia total
Itot = M_PROP*D_PROP^2/12 + M_BELL*R_BELL^2;

% Kecepatan tunak (akar positif)
tau0 = Kt*(V/R - I0);
b    = Kt*Ke/R;
w_ss = (-b + sqrt(b^2 + 4*kQ*tau0))/(2*kQ);

if ~exist('data','dir'), mkdir('data'); end
if ~exist('figures','dir'), mkdir('figures'); end
