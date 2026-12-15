# Grafik laporan. Jalankan:  gnuplot plot.gp
set terminal pdfcairo enhanced font "Helvetica,10" size 5.4in,3.2in linewidth 1.5
set decimalsign ","
set grid lt 1 lc rgb "#d8d8d8" lw 0.6
set tics out nomirror
set border 3
c1 = "#1b6ca8"; c2 = "#d1495b"; c3 = "#2a9d4b"; c4 = "#e08e0b"
rpm(w) = w*60.0/(2.0*pi)
ADA_SL = 0
load "data/flags_simulink.gp"

# ----------------------------------------------- validasi model propeller
set output "figures/fig1_validasi.pdf"
set multiplot layout 1,2
set key inside top left vertical
set xlabel "Putaran (rpm)"; set xtics 2000
set ylabel "Thrust (N)"
plot "data/validasi.dat" u 1:2 w p pt 7 ps 0.6 lc rgb c2 t "data uji", \
     "data/kurva_fit.dat" u 1:2 w l lc rgb c1 t "T = k_T {/Symbol w}^2"
set ylabel "Torsi (N m)"
plot "data/validasi.dat" u 1:3 w p pt 7 ps 0.6 lc rgb c2 t "data uji", \
     "data/kurva_fit.dat" u 1:3 w l lc rgb c1 t "Q = k_Q {/Symbol w}^2"
unset multiplot
set xtics autofreq

set xlabel "Waktu t (s)"
set ylabel "Putaran n (rpm)"
set yrange [0:8000]
set key inside bottom right vertical

# ----------------------------------------------- Python
set output "figures/fig2_python.pdf"
plot "data/python_baseline.dat" u 1:(rpm($2)) w l lw 2 lc rgb "#222222" t "Analitik", \
     "" u 1:(rpm($3)) every 40 w p pt 6 ps 0.6 lc rgb c2 t "Python Euler", \
     "" u 1:(rpm($4)) every 40::20 w p pt 4 ps 0.6 lc rgb c1 t "Python RK4"

# ----------------------------------------------- MATLAB
set output "figures/fig3_matlab.pdf"
plot "data/python_baseline.dat" u 1:(rpm($2)) w l lw 2 lc rgb "#222222" t "Analitik", \
     "data/matlab_baseline.dat" u 1:(rpm($2)) every 40 w p pt 4 ps 0.6 lc rgb c3 t "MATLAB RK4", \
     "" u 1:(rpm($3)) every 40::20 w p pt 6 ps 0.6 lc rgb c4 t "MATLAB ode45"

# ----------------------------------------------- Simulink (bila ada)
if (ADA_SL) {
  set output "figures/fig4_simulink.pdf"
  plot "data/python_baseline.dat" u 1:(rpm($2)) w l lw 2 lc rgb "#222222" t "Analitik", \
       "data/simulink_baseline.dat" u 1:(rpm($2)) every 40 w p pt 8 ps 0.6 lc rgb c2 t "Simulink ode4"
}

# ----------------------------------------------- perbandingan
set output "figures/fig5_banding.pdf"
set multiplot layout 1,2
do for [z=1:2] {
  if (z == 1) { set xrange [0:1]; set yrange [0:8000]; set title "seluruh rentang" }
  else { set xrange [0.34:0.40]; set yrange [6940:7100]; set title "perbesaran di sekitar t_{95}"; unset key }
  if (ADA_SL) {
    plot "data/python_baseline.dat" u 1:(rpm($4)) w l lw 3 lc rgb c1 t "Python", \
         "data/matlab_baseline.dat" u 1:(rpm($2)) w l lw 1.5 dt 2 lc rgb c4 t "MATLAB", \
         "data/simulink_baseline.dat" u 1:(rpm($2)) every 5 w p pt 6 ps 0.4 lc rgb c2 t "Simulink"
  } else {
    plot "data/python_baseline.dat" u 1:(rpm($4)) w l lw 3 lc rgb c1 t "Python", \
         "data/matlab_baseline.dat" u 1:(rpm($2)) w l lw 1.5 dt 2 lc rgb c4 t "MATLAB"
  }
}
unset multiplot
unset title
set xrange [0:1]

# ----------------------------------------------- selisih antar hasil
set output "figures/fig6_selisih.pdf"
set logscale y; set format y "10^{%T}"
set yrange [1e-15:1e-6]
set ylabel "|selisih| (rad/s)"
set key outside top center horizontal
f(x) = abs(x) + 1e-15
if (ADA_SL) {
  plot "data/python_baseline.dat" u 1:(f($6)) w l lc rgb c1 t "Python - analitik", \
       "data/matlab_baseline.dat" u 1:(f($5)) w l lc rgb c4 t "ode45 - Python", \
       "" u 1:(f($4)) w l lc rgb c3 t "MATLAB RK4 - Python", \
       "data/simulink_baseline.dat" u 1:(f($3)) w l lc rgb c2 t "Simulink - Python"
} else {
  plot "data/python_baseline.dat" u 1:(f($6)) w l lc rgb c1 t "Python - analitik", \
       "data/matlab_baseline.dat" u 1:(f($5)) w l lc rgb c4 t "ode45 - Python", \
       "" u 1:(f($4)) w l lc rgb c3 t "MATLAB RK4 - Python"
}
unset logscale; set format y "%g"

# ----------------------------------------------- konvergensi
set output "figures/fig7_konvergensi.pdf"
set logscale xy; set format xy "10^{%T}"
set xrange [3e-4:1e-1]; set yrange [1e-10:1e3]
set xlabel "Langkah waktu {/Symbol D}t (s)"
set ylabel "|galat| pada t = 0,256 s (rad/s)"
set key inside top left vertical
plot "data/konvergensi.dat" u 1:2 w lp pt 6 lc rgb c2 t "Euler", \
     "" u 1:3 w lp pt 4 lc rgb c1 t "RK4", \
     3e3*x w l dt 2 lc rgb "#888888" t "kemiringan 1", \
     1e6*x**4 w l dt 4 lc rgb "#888888" t "kemiringan 4"
unset logscale; set format xy "%g"

# ----------------------------------------------- variasi
set output "figures/fig8_variasi.pdf"
set multiplot layout 1,2
set xrange [0:1]; set yrange [0:11000]
set xlabel "Waktu t (s)"; set ylabel "Putaran n (rpm)"
set key inside bottom right vertical
set title "variasi tegangan (m_p = 13 g)"
plot "data/variasi_V.dat" u 1:2 w l lc rgb c1 t "7,4 V", \
     "" u 1:3 w l lc rgb c3 t "11,1 V", "" u 1:4 w l lc rgb c2 t "14,8 V"
set title "variasi massa propeller (11,1 V)"
set yrange [0:8000]
plot "data/variasi_m.dat" u 1:2 w l lc rgb c1 t "10 g", \
     "" u 1:3 w l lc rgb c3 t "13 g", "" u 1:4 w l lc rgb c2 t "16 g"
unset multiplot
unset title

# ----------------------------------------------- kesetimbangan torsi
set output "figures/fig9_torsi.pdf"
set xrange [0:*]; set yrange [0:*]
set xlabel "Putaran n (rpm)"; set ylabel "Torsi (N m)"
set key inside top right vertical
plot "data/torsi.dat" u 1:2 w l lw 2 lc rgb c1 t "torsi motor {/Symbol t}_m", \
     "" u 1:3 w l lw 2 lc rgb c2 t "torsi hambat {/Symbol t}_d"
unset output
