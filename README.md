# Laporan Dinamika Rotasi Propeller UAV

## Unggah ke Overleaf
New Project > Upload Project > pilih zip ini. Compiler: pdfLaTeX, file utama: main.tex.

## Urutan menjalankan simulasi (dari folder ini)
1. `python3 simulasi.py`        (NumPy)  -> data Python dan angka laporan
2. MATLAB: `simulasi_matlab`             -> data MATLAB (RK4 dan ode45)
3. MATLAB: `buat_simulink`               -> membuat propeller_uav.slx, menjalankannya
4. `gnuplot plot.gp`                     -> semua grafik di figures/
5. Kompilasi main.tex

## Status
- Python dan skrip MATLAB sudah dijalankan (MATLAB diuji dengan GNU Octave 8.4).
  Jalankan ulang langkah 2 di MATLAB asli agar tabel menulis versi MATLAB Anda.
- Simulink BELUM dijalankan. Setelah langkah 3 dan 4, unggah ke Overleaf:
  data/simulink_baseline.dat, data/hasil_simulink.tex, data/flags_simulink.gp,
  seluruh isi figures/. Tabel, grafik, dan teks Simulink terisi otomatis.

## Parameter
Python: bagian atas simulasi.py. MATLAB/Simulink: parameter_propeller.m.
Keduanya harus sama.

## Angka yang masih asumsi (ganti bila sudah diukur)
Massa dan jari-jari rotor motor, eksentrisitas, massa jenis udara, seluruh u(X).
