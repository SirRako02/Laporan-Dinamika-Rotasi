% Membangun model Simulink propeller, menjalankannya (ode4, langkah
% tetap), lalu menyimpan hasil untuk dibandingkan dengan Python.
clear; clc;
parameter_propeller;

mdl = 'propeller_uav';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
open_system(mdl);

% --- Blok -----------------------------------------------------------------
add_block('simulink/Sources/Constant', [mdl '/V_in'], 'Value', 'V', ...
          'Position', [20 85 60 115]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_V'], 'Inputs', '+-', ...
          'Position', [105 90 125 110]);
add_block('simulink/Math Operations/Gain', [mdl '/Inv_R'], 'Gain', '1/R', ...
          'Position', [160 85 210 115]);
add_block('simulink/Sources/Constant', [mdl '/Arus_nol'], 'Value', 'I0', ...
          'Position', [170 150 210 180]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_i'], 'Inputs', '+-', ...
          'Position', [250 90 270 110]);
add_block('simulink/Math Operations/Gain', [mdl '/Gain_Kt'], 'Gain', 'Kt', ...
          'Position', [305 85 355 115]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_tau'], 'Inputs', '+-', ...
          'Position', [400 90 420 110]);
add_block('simulink/Math Operations/Gain', [mdl '/Inv_I'], 'Gain', '1/Itot', ...
          'Position', [455 85 515 115]);
add_block('simulink/Continuous/Integrator', [mdl '/Integrator'], ...
          'InitialCondition', '0', 'Position', [550 85 580 115]);
add_block('simulink/Sinks/To Workspace', [mdl '/omega_ws'], ...
          'VariableName', 'omega_sl', 'SaveFormat', 'Array', ...
          'Position', [660 85 730 115]);
add_block('simulink/Sinks/Scope', [mdl '/Scope'], ...
          'Position', [665 30 695 60]);
add_block('simulink/Math Operations/Product', [mdl '/Kuadrat'], ...
          'Orientation', 'left', 'Position', [500 200 540 240]);
add_block('simulink/Math Operations/Gain', [mdl '/Gain_kQ'], 'Gain', 'kQ', ...
          'Orientation', 'left', 'Position', [420 205 470 235]);
add_block('simulink/Math Operations/Gain', [mdl '/Gain_Ke'], 'Gain', 'Ke', ...
          'Orientation', 'left', 'Position', [300 275 350 305]);

% --- Sambungan ------------------------------------------------------------
sambung = {
    'V_in/1',       'Sum_V/1';
    'Gain_Ke/1',    'Sum_V/2';
    'Sum_V/1',      'Inv_R/1';
    'Inv_R/1',      'Sum_i/1';
    'Arus_nol/1',   'Sum_i/2';
    'Sum_i/1',      'Gain_Kt/1';
    'Gain_Kt/1',    'Sum_tau/1';
    'Gain_kQ/1',    'Sum_tau/2';
    'Sum_tau/1',    'Inv_I/1';
    'Inv_I/1',      'Integrator/1';
    'Integrator/1', 'omega_ws/1';
    'Integrator/1', 'Scope/1';
    'Integrator/1', 'Kuadrat/1';
    'Integrator/1', 'Kuadrat/2';
    'Kuadrat/1',    'Gain_kQ/1';
    'Integrator/1', 'Gain_Ke/1'};
for k = 1:size(sambung, 1)
    add_line(mdl, sambung{k,1}, sambung{k,2}, 'autorouting', 'on');
end

set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
          'FixedStep', 'dt', 'StopTime', 'Tend', ...
          'SaveTime', 'on', 'TimeSaveName', 'tout', ...
          'ReturnWorkspaceOutputs', 'on');
save_system(mdl);

% --- Jalankan dan simpan hasil --------------------------------------------
keluaran = sim(mdl);
t = keluaran.tout(:);
w_sl = keluaran.omega_sl(:);

py = dlmread('data/python_baseline.dat', ' ', 1, 0);
w_py = interp1(py(:,1), py(:,4), t, 'linear', 'extrap');

fid = fopen('data/simulink_baseline.dat', 'w');
fprintf(fid, '# t w_simulink selisih\n');
fprintf(fid, '%.17e %.17e %.17e\n', [t, w_sl, w_sl - w_py]');
fclose(fid);

p = struct('kT', kT, 'kQ', kQ, 'V', V, 'Ke', Ke, 'R', R, 'I', Itot);
fid = fopen('data/hasil_simulink.tex', 'w');
fprintf(fid, '\\newcommand{\\slNama}{Simulink R%s}\n', version('-release'));
tulis_hasil(fid, 'sl', t, w_sl, w_py, 0.95*w_ss, p);
fclose(fid);

fid = fopen('data/flags_simulink.gp', 'w');
fprintf(fid, 'ADA_SL = 1\n');
fclose(fid);

try
    print(['-s' mdl], '-dpng', '-r200', 'figures/simulink_diagram.png');
catch err
    fprintf('Diagram tidak bisa diekspor: %s\n', err.message);
end
[status, ~] = system('gnuplot plot.gp');
if status ~= 0
    fprintf('Gnuplot tidak ditemukan. Jalankan: gnuplot plot.gp\n');
end
