"""Dinamika rotasi propeller UAV: analitik, Euler, dan RK4.

Jalankan:  python3 simulasi.py      (hanya perlu NumPy)
Keluaran:  data/*.dat dan data/*.tex untuk Gnuplot dan LaTeX.
"""
import os
import numpy as np

# ----------------------------------------------------------------------------
# Parameter (harus sama dengan parameter_propeller.m)
# ----------------------------------------------------------------------------
G = 9.81                # m/s^2
RHO = 1.204             # kg/m^3, udara 20 C
D_PROP = 0.254          # m, propeller T1045
M_PROP = 0.013          # kg, massa propeller (data pabrikan)
M_BELL = 0.025          # kg, rotor luar motor (asumsi)
R_BELL = 0.0125         # m, jari-jari rotor luar (asumsi)
KV = 920.0              # rpm/V
KE = 60.0 / (2.0 * np.pi * KV)   # V s/rad, sama dengan KT (N m/A)
I0 = 0.8                # A, arus tanpa beban
R_DATASHEET = 0.115     # ohm, resistansi lilitan
V_UJI = 16.0            # V, tegangan uji pabrikan
V_DASAR = 11.1          # V, kasus dasar (baterai 3S)
T_AKHIR = 1.0           # s
DT = 0.001              # s
P95 = 0.95
E_UNB = 1.0e-4          # m, eksentrisitas massa (asumsi)
V_LIST = [7.4, 11.1, 14.8]
M_LIST = [0.010, 0.013, 0.016]
OUT = "data"

# Data uji pabrikan: motor AIR2216II KV920 + propeller T1045, 16 V
# throttle[%], thrust[g], torsi[N m], arus[A], rpm
UJI = np.array([
    [30, 210, 0.03, 1.44, 4042], [35, 259, 0.04, 1.87, 4469],
    [40, 309, 0.05, 2.29, 4855], [45, 373, 0.05, 2.86, 5301],
    [50, 447, 0.06, 3.60, 5780], [55, 536, 0.08, 4.53, 6298],
    [60, 628, 0.09, 5.61, 6800], [65, 729, 0.10, 6.78, 7281],
    [70, 814, 0.11, 7.92, 7679], [75, 906, 0.12, 9.20, 8096],
    [80, 993, 0.14, 10.59, 8468], [85, 1087, 0.15, 12.11, 8867],
    [90, 1191, 0.16, 13.81, 9257], [95, 1289, 0.18, 15.68, 9675],
    [100, 1332, 0.18, 16.37, 9857]], dtype=float)


def rpm(w):
    return w * 60.0 / (2.0 * np.pi)


# ----------------------------------------------------------------------------
# Identifikasi parameter dari data uji
# ----------------------------------------------------------------------------
def identifikasi():
    """Kuadrat terkecil T = kT w^2 dan Q = kQ w^2, lalu R efektif."""
    w = UJI[:, 4] * 2.0 * np.pi / 60.0
    T = UJI[:, 1] / 1000.0 * G
    Q = UJI[:, 2]
    kT = np.sum(T * w**2) / np.sum(w**4)
    kQ = np.sum(Q * w**2) / np.sum(w**4)
    w100 = w[-1]
    R_eff = (V_UJI - KE * w100) / (I0 + kQ * w100**2 / KE)
    return kT, kQ, R_eff


KT_PROP, KQ_PROP, R_EFF = identifikasi()


# ----------------------------------------------------------------------------
# Model
# ----------------------------------------------------------------------------
def inersia(m_prop=M_PROP, D=D_PROP, m_bell=M_BELL, r_bell=R_BELL):
    """I = I propeller (batang) + I rotor motor (cincin tipis)."""
    return m_prop * D**2 / 12.0 + m_bell * r_bell**2


def koefisien(V, R, ke=KE, i0=I0):
    """tau_m = tau0 - b w."""
    tau0 = ke * (V / R - i0)
    b = ke**2 / R
    return tau0, b


def akar(tau0, b, kQ):
    """Akar kQ w^2 + b w - tau0 = 0."""
    s = np.sqrt(b**2 + 4.0 * kQ * tau0)
    return (-b + s) / (2.0 * kQ), (-b - s) / (2.0 * kQ)


def analitik(t, V, I, R, kQ, ke=KE, i0=I0):
    """w(t), laju lambda, dan akar, untuk w(0) = 0."""
    tau0, b = koefisien(V, R, ke, i0)
    w1, w2 = akar(tau0, b, kQ)
    lam = kQ * (w1 - w2) / I
    E = np.exp(-lam * t)
    w = w1 * (1.0 - E) / (1.0 - (w1 / w2) * E)
    return w, lam, w1, w2


def t_p_analitik(V, I, R, kQ, p=P95, ke=KE, i0=I0):
    _, lam, w1, w2 = analitik(0.0, V, I, R, kQ, ke, i0)
    r = w1 / w2
    return np.log((1.0 - p * r) / (1.0 - p)) / lam


def turunan(w, V, I, R, kQ):
    tau0, b = koefisien(V, R)
    return (tau0 - b * w - kQ * w * w) / I


def euler(V, I, R, kQ, dt, n):
    w = np.zeros(n + 1)
    for k in range(n):
        w[k + 1] = w[k] + dt * turunan(w[k], V, I, R, kQ)
    return w


def rk4(V, I, R, kQ, dt, n):
    w = np.zeros(n + 1)
    for k in range(n):
        y = w[k]
        k1 = turunan(y, V, I, R, kQ)
        k2 = turunan(y + 0.5 * dt * k1, V, I, R, kQ)
        k3 = turunan(y + 0.5 * dt * k2, V, I, R, kQ)
        k4 = turunan(y + dt * k3, V, I, R, kQ)
        w[k + 1] = y + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6.0
    return w


def waktu_capai(t, w, target):
    """Waktu pertama w >= target (interpolasi linear)."""
    j = int(np.argmax(w >= target))
    return t[j - 1] + (target - w[j - 1]) * (t[j] - t[j - 1]) / (w[j] - w[j - 1])


def integral(y, t):
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(t)))


# ----------------------------------------------------------------------------
# Format angka LaTeX (koma desimal)
# ----------------------------------------------------------------------------
def dec(x, fmt):
    s = format(float(x), fmt)
    if "e" in s:
        m, e = s.split("e")
        return ("\\ensuremath{" + m.replace(".", "{,}") + "\\times10^{"
                + str(int(e)) + "}}")
    return s.replace(".", "{,}")


def tulis_tex(nama, makro):
    with open(os.path.join(OUT, nama), "w") as f:
        for k, v in makro.items():
            f.write("\\newcommand{\\%s}{%s}\n" % (k, v))


def simpan(nama, header, kolom):
    np.savetxt(os.path.join(OUT, nama), np.column_stack(kolom),
               header=header, fmt="%.17e", comments="# ")


# ----------------------------------------------------------------------------
def main():
    os.makedirs(OUT, exist_ok=True)
    kT, kQ, R = KT_PROP, KQ_PROP, R_EFF
    I = inersia()
    n = int(round(T_AKHIR / DT))
    t = DT * np.arange(n + 1)
    wa, lam, w1, w2 = analitik(t, V_DASAR, I, R, kQ)
    we = euler(V_DASAR, I, R, kQ, DT, n)
    wr = rk4(V_DASAR, I, R, kQ, DT, n)
    arus = (V_DASAR - KE * wr) / R
    tau_m = KE * (arus - I0)
    tau_d = kQ * wr**2
    ek = 0.5 * I * wr**2
    simpan("python_baseline.dat",
           "t w_analitik w_euler w_rk4 galat_euler galat_rk4 thrust arus "
           "tau_motor tau_drag Ek",
           [t, wa, we, wr, we - wa, wr - wa, kT * wr**2, arus,
            tau_m, tau_d, ek])

    # Besaran yang dibandingkan (pada t = T_AKHIR)
    def ringkas(w_end, tnf):
        return dict(Rpm=dec(rpm(w_end), ".4f"), Tnf=dec(tnf, ".5f"),
                    Thrust=dec(kT * w_end**2, ".4f"),
                    Torsi=dec(kQ * w_end**2, ".5f"),
                    Arus=dec((V_DASAR - KE * w_end) / R, ".4f"),
                    Ek=dec(0.5 * I * w_end**2, ".3f"))

    target = P95 * w1
    tnf_an = t_p_analitik(V_DASAR, I, R, kQ)
    tnf_rk = waktu_capai(t, wr, target)
    m = {}
    for k, v in ringkas(wa[-1], tnf_an).items():
        m["an" + k] = v
    for k, v in ringkas(wr[-1], tnf_rk).items():
        m["py" + k] = v
    m["pySelisih"] = dec(np.max(np.abs(wr - wa)), ".2e")
    m["pySelisihEuler"] = dec(np.max(np.abs(we - wa)), ".3f")
    tulis_tex("hasil_python.tex", m)

    # Neraca energi
    E_in = integral(V_DASAR * arus, t)
    E_R = integral(R * arus**2, t)
    E_0 = integral(KE * I0 * wr, t)
    E_d = integral(kQ * wr**3, t)
    E_k = 0.5 * I * wr[-1]**2
    sisa = abs(E_in - (E_R + E_0 + E_d + E_k)) / E_in * 100

    # Konvergensi pada t_c
    t_c = 0.256
    wc = analitik(t_c, V_DASAR, I, R, kQ)[0]
    dts = [0.064, 0.032, 0.016, 0.008, 0.004, 0.002, 0.001, 0.0005]
    ee, er = [], []
    for dt in dts:
        ns = int(round(t_c / dt))
        ee.append(abs(euler(V_DASAR, I, R, kQ, dt, ns)[-1] - wc))
        er.append(abs(rk4(V_DASAR, I, R, kQ, dt, ns)[-1] - wc))
    simpan("konvergensi.dat", "dt galat_euler galat_rk4", [dts, ee, er])
    orde_e = np.polyfit(np.log(dts), np.log(ee), 1)[0]
    orde_r = np.polyfit(np.log(dts), np.log(er), 1)[0]

    # Validasi data uji
    wu = UJI[:, 4] * 2 * np.pi / 60
    Tu = UJI[:, 1] / 1000 * G
    simpan("validasi.dat", "rpm thrust torsi thrust_fit torsi_fit",
           [UJI[:, 4], Tu, UJI[:, 2], kT * wu**2, kQ * wu**2])
    rg = np.linspace(3500, 10500, 200)
    wg = rg * 2 * np.pi / 60
    simpan("kurva_fit.dat", "rpm thrust torsi", [rg, kT * wg**2, kQ * wg**2])
    rmsT = np.sqrt(np.mean((kT * wu**2 - Tu)**2)) / G * 1000
    rmsQ = np.sqrt(np.mean((kQ * wu**2 - UJI[:, 2])**2))
    w_ds = akar(*koefisien(V_UJI, R_DATASHEET), kQ)[0]
    i_mod = (V_UJI - KE * wu[-1]) / R

    # Kurva torsi motor dan torsi hambat
    wt = np.linspace(0, 1.25 * w1, 200)
    tau0, b = koefisien(V_DASAR, R)
    simpan("torsi.dat", "rpm tau_motor tau_drag",
           [rpm(wt), tau0 - b * wt, kQ * wt**2])

    # Variasi tegangan dan massa propeller
    kol_v = [t] + [rk4(v, I, R, kQ, DT, n) * 60 / (2 * np.pi) for v in V_LIST]
    simpan("variasi_V.dat", "t rpm_7.4V rpm_11.1V rpm_14.8V", kol_v)
    kol_m = [t] + [rk4(V_DASAR, inersia(mm), R, kQ, DT, n) * 60 / (2 * np.pi)
                   for mm in M_LIST]
    simpan("variasi_m.dat", "t rpm_10g rpm_13g rpm_16g", kol_m)
    baris, grid = [], []
    for v in V_LIST:
        for mm in M_LIST:
            Ii = inersia(mm)
            ws = akar(*koefisien(v, R), kQ)[0]
            tp = t_p_analitik(v, Ii, R, kQ)
            cur = (v - KE * ws) / R
            grid.append([v, mm, Ii, rpm(ws), tp, kT * ws**2, cur])
            baris.append("%s & %s & %s & %s & %s & %s & %s \\\\" % (
                dec(v, ".1f"), dec(mm * 1000, ".0f"), dec(Ii * 1e5, ".3f"),
                dec(rpm(ws), ".0f"), dec(tp, ".3f"),
                dec(kT * ws**2, ".2f"), dec(cur, ".1f")))
    grid = np.array(grid)
    simpan("grid.dat", "V m I rpm_ss t95 thrust arus", list(grid.T))
    with open(os.path.join(OUT, "tabel_grid.tex"), "w") as f:
        f.write("\\newcommand{\\gridrows}{%\n" + "\n".join(baris) + "\n}\n")

    # Ketidakpastian (kombinasi linear, parameter dianggap bebas)
    dasar = dict(m_p=M_PROP, D=D_PROP, m_b=M_BELL, r_b=R_BELL, kQ=kQ,
                 R=R, ke=KE, i0=I0, V=V_DASAR)
    u = dict(m_p=0.0005, D=0.001, m_b=0.005, r_b=0.001, kQ=0.05 * kQ,
             R=0.03, ke=0.03 * KE, i0=0.1, V=0.05)

    def keluaran(p):
        Ii = inersia(p["m_p"], p["D"], p["m_b"], p["r_b"])
        tau0, b = koefisien(p["V"], p["R"], p["ke"], p["i0"])
        ws = akar(tau0, b, p["kQ"])[0]
        tp = t_p_analitik(p["V"], Ii, p["R"], p["kQ"], P95, p["ke"], p["i0"])
        return np.array([ws, tp])

    y0 = keluaran(dasar)
    sumbang = {}
    for k in u:
        plus, minus = dict(dasar), dict(dasar)
        plus[k] += u[k]
        minus[k] -= u[k]
        sumbang[k] = np.abs(keluaran(plus) - keluaran(minus)) / 2 / y0 * 100
    total = np.sqrt(sum(v**2 for v in sumbang.values()))
    label = dict(m_p=("Massa propeller $m_p$", "0{,}5 g"),
                 D=("Diameter $D$", "1 mm"),
                 m_b=("Massa rotor motor $m_r$", "5 g"),
                 r_b=("Jari-jari rotor $r_r$", "1 mm"),
                 kQ=("Koefisien hambat $k_Q$", "5\\,\\%"),
                 R=("Resistansi efektif $R$", "0{,}03 $\\Omega$"),
                 ke=("Konstanta motor $K_e$", "3\\,\\%"),
                 i0=("Arus tanpa beban $i_0$", "0{,}1 A"),
                 V=("Tegangan $V$", "0{,}05 V"))
    with open(os.path.join(OUT, "tabel_u.tex"), "w") as f:
        f.write("\\newcommand{\\urows}{%\n")
        for k in u:
            f.write("%s & %s & %s & %s \\\\\n" % (
                label[k][0], label[k][1], dec(sumbang[k][0], ".2f"),
                dec(sumbang[k][1], ".2f")))
        f.write("}\n")

    # Angka umum untuk laporan
    F_unb = M_PROP * E_UNB * w1**2
    # Arus saat start (w = 0) dan lamanya arus di atas batas puncak motor
    i_awal = V_DASAR / R
    w_batas = (V_DASAR - 17.0 * R) / KE
    t_batas = t_p_analitik(V_DASAR, I, R, kQ, p=w_batas / w1)
    print("i_awal=%.2f A, di atas 17 A selama %.3f s" % (i_awal, t_batas))
    tulis_tex("results_table.tex", dict(
        resIawal=dec(i_awal, ".0f"), resTbatas=dec(t_batas, ".2f"),
        resKT=dec(kT, ".3e"), resKQ=dec(kQ, ".3e"),
        resCT=dec(kT * 4 * np.pi**2 / (RHO * D_PROP**4), ".3f"),
        resCP=dec(kQ * 8 * np.pi**3 / (RHO * D_PROP**5), ".4f"),
        resR=dec(R, ".3f"), resKe=dec(KE, ".5f"),
        resIp=dec(M_PROP * D_PROP**2 / 12, ".3e"),
        resIr=dec(M_BELL * R_BELL**2, ".2e"), resI=dec(I, ".3e"),
        resTauNol=dec(tau0, ".4f"), resB=dec(b, ".3e"),
        resWsatu=dec(w1, ".2f"), resWdua=dec(w2, ".1f"),
        resLam=dec(lam, ".3f"), resTnf=dec(tnf_an, ".3f"),
        resRpm=dec(rpm(w1), ".0f"), resThrust=dec(kT * w1**2, ".2f"),
        resThrustGf=dec(kT * w1**2 / G * 1000, ".0f"),
        resTorsi=dec(kQ * w1**2, ".3f"),
        resArus=dec((V_DASAR - KE * w1) / R, ".1f"),
        resEk=dec(0.5 * I * w1**2, ".1f"),
        resRmsT=dec(rmsT, ".1f"), resRmsQ=dec(rmsQ, ".4f"),
        resRpmDs=dec(rpm(w_ds), ".0f"),
        resErrDs=dec((rpm(w_ds) / UJI[-1, 4] - 1) * 100, ".0f"),
        resImod=dec(i_mod, ".1f"),
        resErrI=dec((i_mod / UJI[-1, 3] - 1) * 100, ".0f"),
        resEin=dec(E_in, ".3f"), resER=dec(E_R, ".3f"),
        resEzero=dec(E_0, ".3f"), resEd=dec(E_d, ".3f"),
        resEkAkhir=dec(E_k, ".3f"), resSisa=dec(sisa, ".1e"),
        resOrdeE=dec(orde_e, ".2f"), resOrdeR=dec(orde_r, ".2f"),
        resUw=dec(total[0], ".1f"), resUt=dec(total[1], ".1f"),
        resFunb=dec(F_unb, ".2f"), resFreq=dec(w1 / (2 * np.pi), ".0f"),
        resMkor=dec(M_PROP * E_UNB / 0.10 * 1e6, ".0f")))

    print("kT=%.5e kQ=%.5e R_eff=%.4f I=%.5e" % (kT, kQ, R, I))
    print("w_ss=%.2f rad/s (%.1f rpm) lambda=%.3f t95=%.4f s"
          % (w1, rpm(w1), lam, tnf_an))
    print("galat maks RK4=%.2e Euler=%.3f rad/s" %
          (np.max(np.abs(wr - wa)), np.max(np.abs(we - wa))))
    print("orde Euler=%.3f RK4=%.3f  sisa energi=%.2e %%" %
          (orde_e, orde_r, sisa))
    print("rpm datasheet R=%.0f  i_model=%.2f  u_w=%.2f%% u_t=%.2f%%" %
          (rpm(w_ds), i_mod, total[0], total[1]))
    print("CT=%.4f CP=%.4f rmsT=%.1f g rmsQ=%.4f" %
          (kT * 4 * np.pi**2 / (RHO * D_PROP**4),
           kQ * 8 * np.pi**3 / (RHO * D_PROP**5), rmsT, rmsQ))
    for row in grid:
        print(np.round(row, 6))


if __name__ == "__main__":
    main()
