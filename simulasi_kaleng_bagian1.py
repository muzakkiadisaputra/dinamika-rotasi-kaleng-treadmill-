"""
SIMULASI FISIKA TERAPAN - BAGIAN 1 (3 MATERI INTI)
Objek  : Kaleng kosong ukuran sedang-besar (silinder berongga tipis, beta = 1.0)
         di atas sabuk treadmill (GLBB bertahap -> GLB)
Materi :
  1. Subbab 1.1 - Kinematika Rotasi & Analogi Translasi-Rotasi
  2. Subbab 1.5 - Momen Inersia (beta = 1.0, sumbu simetri pusat massa) & Hukum II Newton Rotasi
  3. Subbab 1.7 - Gerak Menggelinding Tanpa Slip vs Kondisi Slip

Standar Notasi Modul (Departemen Teknik Instrumentasi, Vokasi ITS):
  - Kecepatan sudut (omega) : rad/s
  - Percepatan sudut (alpha): rad/s^2
  - Torsi (tau)             : N m (dalam modul ekstensi)
  - Sumbu putar             : sumbu simetri yang melalui pusat massa kaleng
"""

import os
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation, PillowWriter


# ==============================================================================
# 1. PARAMETER FISIS & KONFIGURASI TREADMILL (KALENG SEDANG-BESAR KOSONG)
# ==============================================================================
def get_default_params():
    M = 0.120           # Massa kaleng kosong (kg) -> 120 gram
    R = 0.050           # Jari-jari luar kaleng (m) -> 50 mm (diameter 100 mm)
    beta = 1.0          # Faktor bentuk silinder berongga tipis (kaleng kosong)
    g = 9.8             # Percepatan gravitasi (m/s^2) sesuai modul
    mu_s = 0.35         # Koefisien gesek statis (kaleng tinplate - sabuk PVC/karet)
    mu_k = 0.25         # Koefisien gesek kinetis
    L_sabuk = 1.40      # Panjang efektif sabuk treadmill (m)

    # Momen inersia terhadap sumbu simetri yang melalui pusat massa kaleng
    I_cm = beta * M * (R ** 2)

    # Batas percepatan sabuk maksimum sebelum terjadi slip
    a_sabuk_maks = mu_s * g * (1.0 + 1.0 / beta)

    return {
        "M": M,
        "R": R,
        "beta": beta,
        "g": g,
        "mu_s": mu_s,
        "mu_k": mu_k,
        "L_sabuk": L_sabuk,
        "I_cm": I_cm,
        "a_sabuk_maks": a_sabuk_maks,
    }


# ==============================================================================
# 2. PROFIL KECEPATAN SABUK (GLBB BERTAHAP -> GLB)
# ==============================================================================
def profil_sabuk_tanpa_slip(t):
    """
    Skenario A (Tanpa Slip, total waktu = 4.0 s):
      - 0.0 -> 1.5 s : GLBB 1 (0.00 -> 0.60 m/s, a1 = 0.40 m/s^2)
      - 1.5 -> 2.5 s : GLB 1  (konstan 0.60 m/s)
      - 2.5 -> 3.0 s : GLBB 2 (0.60 -> 1.20 m/s, a2 = 1.20 m/s^2)
      - 3.0 -> 4.0 s : GLB 2  (konstan 1.20 m/s)
    """
    v_sabuk = np.zeros_like(t)
    a_sabuk = np.zeros_like(t)
    fase = []

    for i, ti in enumerate(t):
        if ti < 1.5:
            a_sabuk[i] = 0.40
            v_sabuk[i] = 0.40 * ti
            fase.append("GLBB 1")
        elif ti < 2.5:
            a_sabuk[i] = 0.0
            v_sabuk[i] = 0.60
            fase.append("GLB 1")
        elif ti < 3.0:
            a_sabuk[i] = 1.20
            v_sabuk[i] = 0.60 + 1.20 * (ti - 2.5)
            fase.append("GLBB 2")
        else:
            a_sabuk[i] = 0.0
            v_sabuk[i] = 1.20
            fase.append("GLB 2")

    return v_sabuk, a_sabuk, fase


def profil_sabuk_slip(t):
    """
    Skenario B (Pemicu Slip, total waktu = 2.0 s):
      - 0.00 -> 0.15 s : GLBB ekstrem (0.00 -> 1.35 m/s, a = 9.00 m/s^2 > 6.86 m/s^2)
      - 0.15 -> 2.00 s : GLB (konstan 1.35 m/s) hingga kaleng sinkron kembali
    """
    v_sabuk = np.zeros_like(t)
    a_sabuk = np.zeros_like(t)

    for i, ti in enumerate(t):
        if ti < 0.15:
            a_sabuk[i] = 9.00
            v_sabuk[i] = 9.00 * ti
        else:
            a_sabuk[i] = 0.0
            v_sabuk[i] = 1.35

    return v_sabuk, a_sabuk


# ==============================================================================
# 3. SOLVER DINAMIKA MENGGELINDING (TANPA SLIP & SLIP)
# ==============================================================================
def simulasi_dinamika(t, v_sabuk, a_sabuk, params):
    """
    Menyelesaikan gerak translasi (x_cm, v_cm, a_cm) dan rotasi (theta, omega, alpha)
    dengan konvensi:
      - Sabuk bergerak ke kanan (+x)
      - Rotasi berlawanan arah jarum jam / CCW bernilai positif (+omega, +alpha)
      - Syarat tanpa slip: v_cm - v_sabuk = -omega * R  <=>  v_cm + omega * R = v_sabuk
    """
    M = params["M"]
    R = params["R"]
    beta = params["beta"]
    g = params["g"]
    mu_s = params["mu_s"]
    mu_k = params["mu_k"]

    n = len(t)
    dt = t[1] - t[0]

    x_cm = np.zeros(n)
    v_cm = np.zeros(n)
    a_cm = np.zeros(n)
    theta = np.zeros(n)
    omega = np.zeros(n)
    alpha = np.zeros(n)
    f_gesek = np.zeros(n)
    slip_flag = np.zeros(n, dtype=bool)

    f_s_maks = mu_s * M * g
    f_k = mu_k * M * g
    tol_v = 1e-4  # toleransi sinkronisasi kecepatan relatif (m/s)

    for i in range(n):
        # Kecepatan titik kontak kaleng terhadap tanah: v_kontak = v_cm + omega * R
        v_kontak = v_cm[i] + omega[i] * R
        v_rel = v_kontak - v_sabuk[i]  # nol jika tidak slip

        # Cek apakah sedang slip atau gaya gesek statis yang dibutuhkan melebihi batas
        f_statis_butuh = (beta / (1.0 + beta)) * M * abs(a_sabuk[i])

        if abs(v_rel) > tol_v or f_statis_butuh > f_s_maks:
            # --- FASE SLIP (Gaya gesek kinetis) ---
            slip_flag[i] = True
            arah = 1.0 if v_sabuk[i] >= v_kontak else -1.0
            f_gesek[i] = arah * f_k
            a_cm[i] = f_gesek[i] / M
            alpha[i] = f_gesek[i] / (beta * M * R)
        else:
            # --- FASE MENGGELINDING TANPA SLIP (Gaya gesek statis) ---
            slip_flag[i] = False
            f_gesek[i] = (beta / (1.0 + beta)) * M * a_sabuk[i]
            a_cm[i] = (beta / (1.0 + beta)) * a_sabuk[i]
            alpha[i] = a_sabuk[i] / ((1.0 + beta) * R)

        # Integrasi langkah waktu berikutnya (Semi-implicit / Euler-Cromer)
        if i < n - 1:
            v_next = v_cm[i] + a_cm[i] * dt
            w_next = omega[i] + alpha[i] * dt

            # Tangkap momen sinkronisasi jika melintasi v_kontak == v_sabuk
            v_rel_next = (v_next + w_next * R) - v_sabuk[i + 1]
            if slip_flag[i] and (v_rel * v_rel_next <= 0) and (abs(a_sabuk[i + 1]) <= params["a_sabuk_maks"]):
                # Proyeksi tepat ke kondisi tanpa slip
                selisih = v_rel_next
                v_next -= selisih * (beta / (1.0 + beta))
                w_next -= selisih / ((1.0 + beta) * R)

            v_cm[i + 1] = v_next
            omega[i + 1] = w_next
            x_cm[i + 1] = x_cm[i] + 0.5 * (v_cm[i] + v_next) * dt
            theta[i + 1] = theta[i] + 0.5 * (omega[i] + w_next) * dt

    v_rel_arr = (v_cm + omega * R) - v_sabuk
    return {
        "t": t,
        "v_sabuk": v_sabuk,
        "a_sabuk": a_sabuk,
        "x_cm": x_cm,
        "v_cm": v_cm,
        "a_cm": a_cm,
        "theta": theta,
        "omega": omega,
        "alpha": alpha,
        "f_gesek": f_gesek,
        "v_rel": v_rel_arr,
        "slip_flag": slip_flag,
    }


# ==============================================================================
# 4. VISUALISASI GRAFIK (3 MATERI INTI)
# ==============================================================================
def plot_hasil_bagian1(res_a, res_b, params, save_path=None, show=True):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), dpi=130)
    fig.suptitle(
        "Simulasi Kaleng Kosong di Atas Treadmill (3 Materi Inti: Subbab 1.1, 1.5, 1.7)\n"
        f"M = {params['M']:.3f} kg | R = {params['R']*100:.1f} cm | "
        f"beta = {params['beta']:.1f} | I_cm = {params['I_cm']:.2e} kg m^2 (sumbu simetri PM)",
        fontsize=12, fontweight="bold", y=0.98
    )

    t_a = res_a["t"]
    R = params["R"]

    # Panel 1: Subbab 1.1 & 1.7 - Kecepatan Linier & Syarat Tanpa Slip
    ax = axes[0, 0]
    ax.plot(t_a, res_a["v_sabuk"], "k--", lw=2.0, label=r"$v_{\mathrm{sabuk}}$ (GLBB $\rightarrow$ GLB)")
    ax.plot(t_a, res_a["v_cm"], "b-", lw=2.0, label=r"$v_{\mathrm{cm}}$ (translasi PM)")
    ax.plot(t_a, res_a["omega"] * R, "r:", lw=2.2, label=r"$\omega R$ (komponen rotasi)")
    ax.axvspan(0, 1.5, color="#e3f2fd", alpha=0.5, label="GLBB 1 / GLBB 2")
    ax.axvspan(2.5, 3.0, color="#e3f2fd", alpha=0.5)
    ax.set_title("1. Kinematika & Syarat Tanpa Slip (Subbab 1.1 & 1.7)")
    ax.set_xlabel("Waktu t (s)")
    ax.set_ylabel("Kecepatan (m/s)")
    ax.legend(loc="upper left", fontsize=8.5)

    # Panel 2: Subbab 1.1 & 1.5 - Kecepatan Sudut (omega) & Percepatan Sudut (alpha)
    ax1 = axes[0, 1]
    ax2 = ax1.twinx()
    l1, = ax1.plot(t_a, res_a["omega"], color="#1565c0", lw=2.2, label=r"$\omega$ (rad/s)")
    l2, = ax2.plot(t_a, res_a["alpha"], color="#d84315", lw=1.8, ls="-.", label=r"$\alpha$ (rad/s$^2$)")
    ax1.set_title("2. Kinematika Rotasi: omega & alpha (Subbab 1.1 & 1.5)")
    ax1.set_xlabel("Waktu t (s)")
    ax1.set_ylabel(r"Kecepatan Sudut $\omega$ (rad/s)", color="#1565c0")
    ax2.set_ylabel(r"Percepatan Sudut $\alpha$ (rad/s$^2$)", color="#d84315")
    ax2.grid(False)
    ax1.legend([l1, l2], [l1.get_label(), l2.get_label()], loc="upper left", fontsize=8.5)

    # Panel 3: Subbab 1.5 & 1.7 - Gaya Gesek Statis vs Batas Slip
    ax = axes[1, 0]
    f_s_maks = params["mu_s"] * params["M"] * params["g"]
    ax.plot(t_a, res_a["f_gesek"], color="#2e7d32", lw=2.2, label=r"Gaya gesek statis $f_s$ (Skenario A)")
    ax.axhline(f_s_maks, color="red", ls="--", lw=1.6, label=rf"Batas maks $f_{{s,\mathrm{{maks}}}} = {f_s_maks:.3f}$ N")
    ax.set_title("3. Dinamika Gaya Gesek pada Fase GLBB & GLB (Subbab 1.5)")
    ax.set_xlabel("Waktu t (s)")
    ax.set_ylabel("Gaya Gesek (N)")
    ax.set_ylim(-0.02, f_s_maks * 1.25)
    ax.legend(loc="upper right", fontsize=8.5)

    # Panel 4: Subbab 1.7 - Posisi x_cm terhadap panjang sabuk & Perbandingan Slip (Skenario B)
    ax = axes[1, 1]
    ax.plot(t_a, res_a["x_cm"], "b-", lw=2.0, label=r"$x_{\mathrm{cm}}$ Skenario A (Tanpa Slip)")
    ax.plot(res_b["t"], res_b["x_cm"], color="#ef6c00", lw=2.0, ls="-.", label=r"$x_{\mathrm{cm}}$ Skenario B (Slip Awal)")
    ax.axhline(params["L_sabuk"], color="crimson", ls="--", lw=1.6, label=rf"Batas panjang sabuk $L = {params['L_sabuk']:.2f}$ m")
    ax.set_title("4. Posisi Pusat Massa vs Panjang Sabuk (Subbab 1.7)")
    ax.set_xlabel("Waktu t (s)")
    ax.set_ylabel(r"Posisi $x_{\mathrm{cm}}$ (m)")
    ax.set_ylim(0, params["L_sabuk"] * 1.15)
    ax.legend(loc="lower right", fontsize=8.5)

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    if save_path:
        plt.savefig(save_path, dpi=150)
        print(f"[OK] Grafik Bagian 1 tersimpan di: {save_path}")
    if show:
        plt.show()
    else:
        plt.close(fig)


# ==============================================================================
# 5. SIMULASI ANIMASI KALENG BERPUTAR DI ATAS TREADMILL
# ==============================================================================
def buat_animasi_treadmill(res, params, save_gif_path=None, show=True):
    """
    Membuat animasi interaktif (untuk VS Code) dan opsional ekspor GIF
    yang mengilustrasikan kaleng kosong berotasi CCW di atas sabuk treadmill.
    """
    R = params["R"]
    L = params["L_sabuk"]

    # Subsampling frame agar animasi halus (~25 fps untuk 4 detik = 100 frame)
    step = max(1, len(res["t"]) // 100)
    idx_frames = np.arange(0, len(res["t"]), step)

    fig, ax = plt.subplots(figsize=(11, 4.8), dpi=120)
    ax.set_xlim(-0.15, L + 0.18)
    ax.set_ylim(-0.14, 0.30)
    ax.set_aspect("equal")
    ax.set_title(
        "Simulasi Animasi: Kaleng Kosong (beta = 1.0) Berotasi di Atas Treadmill",
        fontsize=12, fontweight="bold", pad=10
    )
    ax.set_xlabel("Posisi Horizontal x (m)")
    ax.set_ylabel("Ketinggian y (m)")
    ax.grid(True, alpha=0.25)

    # Gambar rangka treadmill statis
    belt_y_top = 0.0
    belt_thickness = 0.035
    deck = patches.Rectangle(
        (0.0, -belt_thickness), L, belt_thickness,
        facecolor="#37474f", edgecolor="#263238", lw=1.5, zorder=1
    )
    ax.add_patch(deck)

    # Roller kiri & kanan
    r_roller = belt_thickness / 2.0
    ax.add_patch(patches.Circle((0.0, -r_roller), r_roller * 1.15, facecolor="#78909c", edgecolor="black", zorder=2))
    ax.add_patch(patches.Circle((L, -r_roller), r_roller * 1.15, facecolor="#78909c", edgecolor="black", zorder=2))

    # Penanda sabuk (belt ticks) untuk memperlihatkan pergerakan sabuk ke kanan
    n_ticks = 14
    tick_spacing = L / n_ticks
    tick_x0 = np.linspace(0, L - tick_spacing, n_ticks)
    belt_ticks, = ax.plot(tick_x0, np.full_like(tick_x0, -0.008), "|", color="#ffd54f", ms=10, mew=2, zorder=2)

    # Hitung perpindahan sabuk (integral v_sabuk dt)
    dt = res["t"][1] - res["t"][0]
    x_sabuk = np.concatenate([[0.0], np.cumsum(0.5 * (res["v_sabuk"][:-1] + res["v_sabuk"][1:]) * dt)])

    # Gambar kaleng kosong (cincin luar + cincin dalam + jari-jari penanda rotasi)
    can_outer = patches.Circle((0.0, R), R, facecolor="#e0f7fa", edgecolor="#006064", lw=2.5, zorder=3)
    can_inner = patches.Circle((0.0, R), R * 0.84, facecolor="white", edgecolor="#00838f", lw=1.2, ls="--", zorder=4)
    ax.add_patch(can_outer)
    ax.add_patch(can_inner)

    spoke1, = ax.plot([], [], color="#d84315", lw=2.5, zorder=5)   # Penanda rotasi utama
    spoke2, = ax.plot([], [], color="#006064", lw=1.5, ls=":", zorder=5)  # Penanda tegak lurus
    center_dot, = ax.plot([], [], "ko", ms=4, zorder=6)

    # Teks HUD status real-time
    hud_text = ax.text(
        0.02, 0.94, "", transform=ax.transAxes, va="top", ha="left",
        fontsize=9.5, family="monospace",
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#fffde7", edgecolor="#fbc02d", alpha=0.95)
    )

    def init():
        spoke1.set_data([], [])
        spoke2.set_data([], [])
        center_dot.set_data([], [])
        hud_text.set_text("")
        return can_outer, can_inner, spoke1, spoke2, center_dot, belt_ticks, hud_text

    def update(frame_idx):
        xc = res["x_cm"][frame_idx]
        th = res["theta"][frame_idx]  # Positif = berlawanan arah jarum jam (CCW)
        xs = x_sabuk[frame_idx]

        # Update posisi kaleng
        can_outer.center = (xc, R)
        can_inner.center = (xc, R)
        center_dot.set_data([xc], [R])

        # Update jari-jari penanda rotasi CCW: sudut bertambah -> rotasi berlawanan jarum jam
        x1 = xc + R * 0.90 * np.cos(th)
        y1 = R + R * 0.90 * np.sin(th)
        spoke1.set_data([xc, x1], [R, y1])

        x2 = xc + R * 0.90 * np.cos(th + np.pi / 2.0)
        y2 = R + R * 0.90 * np.sin(th + np.pi / 2.0)
        spoke2.set_data([xc, x2], [R, y2])

        # Update pergerakan sabuk ke kanan
        new_ticks = (tick_x0 + xs) % L
        belt_ticks.set_data(new_ticks, np.full_like(new_ticks, -0.008))

        status = "SLIP (f_k)" if res["slip_flag"][frame_idx] else "TANPA SLIP (f_s)"
        ti = res["t"][frame_idx]
        fase_str = "GLBB 1" if ti < 1.5 else ("GLB 1" if ti < 2.5 else ("GLBB 2" if ti < 3.0 else "GLB 2"))
        hud_text.set_text(
            f"t = {ti:4.2f} s  [{fase_str}]  Status: {status}\n"
            f"v_sabuk = {res['v_sabuk'][frame_idx]:5.2f} m/s | v_cm = {res['v_cm'][frame_idx]:5.2f} m/s\n"
            f"omega   = {res['omega'][frame_idx]:5.2f} rad/s | x_cm = {xc:5.2f} / {L:.2f} m"
        )
        return can_outer, can_inner, spoke1, spoke2, center_dot, belt_ticks, hud_text

    anim = FuncAnimation(fig, update, frames=idx_frames, init_func=init, interval=40, blit=True)

    if save_gif_path:
        anim.save(save_gif_path, writer=PillowWriter(fps=25))
        print(f"[OK] Animasi GIF tersimpan di: {save_gif_path}")

    if show:
        plt.show()
    else:
        plt.close(fig)

    return anim


# ==============================================================================
# 6. FUNGSI UTAMA (DAPAT DI-IMPORT OLEH MODUL EKSTENSI)
# ==============================================================================
def jalankan_simulasi_utama(tampilkan_plot=True, simpan_file=True, output_dir=None):
    if output_dir is None:
        output_dir = os.path.dirname(os.path.abspath(__file__))

    params = get_default_params()

    # Skenario A: Tanpa Slip (t = 0 -> 4.0 s)
    t_a = np.linspace(0.0, 4.0, 2001)
    v_sab_a, a_sab_a, _ = profil_sabuk_tanpa_slip(t_a)
    res_a = simulasi_dinamika(t_a, v_sab_a, a_sab_a, params)

    # Skenario B: Terjadi Slip Awal (t = 0 -> 2.0 s)
    t_b = np.linspace(0.0, 2.0, 2001)
    v_sab_b, a_sab_b = profil_sabuk_slip(t_b)
    res_b = simulasi_dinamika(t_b, v_sab_b, a_sab_b, params)

    # Cetak ringkasan hasil ke terminal
    print("=" * 68)
    print("RINGKASAN SIMULASI BAGIAN 1 (3 MATERI INTI: SUBBAB 1.1, 1.5, 1.7)")
    print("=" * 68)
    print(f"Objek           : Kaleng kosong sedang-besar (beta = {params['beta']:.1f})")
    print(f"Massa (M)       : {params['M']:.3f} kg | Jari-jari (R): {params['R']:.3f} m")
    print(f"Momen Inersia   : I_cm = {params['I_cm']:.4e} kg m^2 (terhadap sumbu simetri pusat massa)")
    print(f"Batas Tanpa Slip: a_sabuk,maks = {params['a_sabuk_maks']:.2f} m/s^2")
    print("-" * 68)
    print("Skenario A (Tanpa Slip, t = 4.00 s):")
    print(f"  v_sabuk akhir : {res_a['v_sabuk'][-1]:.3f} m/s")
    print(f"  v_cm akhir    : {res_a['v_cm'][-1]:.3f} m/s")
    print(f"  omega akhir   : {res_a['omega'][-1]:.3f} rad/s (CCW)")
    print(f"  x_cm akhir    : {res_a['x_cm'][-1]:.3f} m <= L_sabuk ({params['L_sabuk']:.2f} m)")
    print(f"  Maks |v_rel|  : {np.max(np.abs(res_a['v_rel'])):.2e} m/s (terbukti tanpa slip)")
    print("-" * 68)
    idx_sync = np.where(~res_b["slip_flag"])[0]
    t_sync = res_b["t"][idx_sync[idx_sync > 10][0]] if np.any(idx_sync > 10) else np.nan
    print("Skenario B (Pemicu Slip a_sabuk = 9.00 m/s^2, t = 2.00 s):")
    print(f"  Durasi slip   : 0.00 s -> {t_sync:.3f} s (sinkronisasi kembali)")
    print(f"  x_cm akhir    : {res_b['x_cm'][-1]:.3f} m <= L_sabuk ({params['L_sabuk']:.2f} m)")
    print("=" * 68)

    grafik_path = os.path.join(output_dir, "grafik_bagian1_3materi.png") if simpan_file else None
    gif_path = os.path.join(output_dir, "animasi_kaleng_treadmill.gif") if simpan_file else None

    plot_hasil_bagian1(res_a, res_b, params, save_path=grafik_path, show=tampilkan_plot)
    buat_animasi_treadmill(res_a, params, save_gif_path=gif_path, show=tampilkan_plot)

    return {"params": params, "res_a": res_a, "res_b": res_b}


if __name__ == "__main__":
    # Saat dijalankan di VS Code: grafik dan animasi akan langsung muncul & tersimpan
    jalankan_simulasi_utama(tampilkan_plot=True, simpan_file=True)