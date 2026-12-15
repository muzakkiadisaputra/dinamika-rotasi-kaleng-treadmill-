"""
MODUL INSTRUMENTASI - SIMULASI ROTARY ENCODER KECEPATAN SABUK TREADMILL
Cara pakai: Letakkan di folder yang sama dengan 'simulasi_kaleng_bagian1.py',
lalu jalankan: python simulasi_encoder_sabuk.py

Spesifikasi Realistis (Lab Teknik Instrumentasi):
  - Sensor  : Rotary Encoder Inkremental 600 PPR (mode kuadratur 4x -> 2400 CPR)
  - Roller  : Jari-jari nominal r_nom = 0.0250 m (diameter 50 mm)
  - Bias    : Jari-jari efektif aktual r_akt = 0.0254 m (+0.4 mm akibat tebal sabuk)
  - Sampling: f_s = 20 Hz (dt_s = 0.05 s), persis pencacah pulsa mikrokontroler
  - Mengikuti penuh parameter studi kasus utama (L_sabuk = 1.40 m, t = 4.0 s & 2.0 s)
"""

import os
import numpy as np
import matplotlib.pyplot as plt
from simulasi_kaleng_bagian1 import jalankan_simulasi_utama


def simulasi_pembacaan_encoder(res, params, r_nom=0.0250, tebal_sabuk_bias=0.0004, cpr=2400, dt_s=0.05):
    """
    Mensimulasikan pencacahan pulsa (integer counts) rotary encoder pada poros roller.
    """
    t = res["t"]
    v_sabuk = res["v_sabuk"]
    dt_sim = t[1] - t[0]

    # Jari-jari efektif aktual roller+sabuk vs nominal di program mikrokontroler
    r_akt = r_nom + tebal_sabuk_bias

    # Sudut putar aktual roller (rad): theta_roller = integral (v_sabuk / r_akt) dt
    omega_roller_akt = v_sabuk / r_akt
    theta_roller = np.concatenate([[0.0], np.cumsum(0.5 * (omega_roller_akt[:-1] + omega_roller_akt[1:]) * dt_sim)])

    # Subsampling pada waktu baca mikrokontroler (20 Hz -> tiap 0.05 s)
    step = max(1, int(round(dt_s / dt_sim)))
    idx_s = np.arange(0, len(t), step)
    t_s = t[idx_s]
    v_true_s = v_sabuk[idx_s]
    a_true_s = res["a_sabuk"][idx_s]

    # Pencacahan pulsa integer oleh hardware counter encoder
    sudut_per_count = (2.0 * np.pi) / cpr
    total_counts = np.floor(theta_roller[idx_s] / sudut_per_count)
    delta_counts = np.diff(total_counts, prepend=0.0)

    # Konversi balik di mikrokontroler (pakai r_nom)
    omega_roller_ukur = (delta_counts * sudut_per_count) / dt_s
    v_ukur = omega_roller_ukur * r_nom
    v_ukur[0] = 0.0  # t = 0 dimulai dari diam

    # Hitung percepatan terukur dari turunan beda hingga (untuk deteksi batas slip)
    a_ukur = np.zeros_like(v_ukur)
    a_ukur[1:] = np.diff(v_ukur) / dt_s

    # Deteksi slip berdasarkan batas a_sabuk_maks = 6.86 m/s^2
    alarm_slip = a_ukur > params["a_sabuk_maks"]
    galat_v = v_ukur - v_true_s

    return {
        "t_full": t,
        "v_full": v_sabuk,
        "a_full": res["a_sabuk"],
        "t_s": t_s,
        "v_true_s": v_true_s,
        "a_true_s": a_true_s,
        "v_ukur": v_ukur,
        "a_ukur": a_ukur,
        "alarm_slip": alarm_slip,
        "galat_v": galat_v,
        "delta_v_min": sudut_per_count * r_nom / dt_s,
    }


def plot_encoder_sabuk(enc_a, enc_b, params, save_path=None, show=True):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
    fig, axes = plt.subplots(2, 2, figsize=(12.2, 7.6), dpi=120, layout="constrained")
    fig.get_layout_engine().set(h_pad=0.08, w_pad=0.06, hspace=0.08, wspace=0.08)
    fig.suptitle(
        "Simulasi Instrumentasi: Rotary Encoder 600 PPR (2400 CPR) pada Poros Roller Sabuk\n"
        f"r_roller = 2.5 cm | Sampling 20 Hz | Resolusi dv = {enc_a['delta_v_min']*1000:.2f} mm/s | L_sabuk = {params['L_sabuk']:.2f} m",
        fontsize=11.5, fontweight="bold"
    )

    # Panel 1: Skenario A - Kecepatan Sabuk Aktual vs Bacaan Encoder
    ax = axes[0, 0]
    ax.plot(enc_a["t_full"], enc_a["v_full"], "b-", lw=2.0, label=r"$v_{\mathrm{sabuk}}$ aktual")
    ax.step(enc_a["t_s"], enc_a["v_ukur"], where="post", color="#d84315", lw=1.4, label="Bacaan Encoder (20 Hz)")
    ax.set_title("1. Skenario A: Kecepatan Sabuk Terukur (Tanpa Slip)", fontsize=10.5)
    ax.set_xlabel("Waktu t (s)")
    ax.set_ylabel("Kecepatan Sabuk (m/s)")
    ax.legend(loc="upper left", fontsize=8.5)

    # Panel 2: Skenario A - Percepatan Terukur vs Batas Slip
    ax = axes[0, 1]
    ax.step(enc_a["t_s"], enc_a["a_ukur"], where="post", color="#2e7d32", lw=1.8, label=r"$a_{\mathrm{sabuk}}$ dari Encoder")
    ax.axhline(params["a_sabuk_maks"], color="crimson", ls="--", lw=1.6,
               label=rf"Batas Slip = {params['a_sabuk_maks']:.2f} m/s$^2$")
    ax.set_title("2. Skenario A: Deteksi Percepatan (Aman < 6.86 m/s^2)", fontsize=10.5)
    ax.set_xlabel("Waktu t (s)")
    ax.set_ylabel(r"Percepatan Sabuk (m/s$^2$)")
    ax.set_ylim(-0.5, 8.0)
    ax.legend(loc="upper right", fontsize=8.5)

    # Panel 3: Skenario B - Deteksi Sentakan Pemicu Slip oleh Encoder
    ax = axes[1, 0]
    ax.step(enc_b["t_s"], enc_b["a_ukur"], where="post", color="#ef6c00", lw=2.0, label=r"$a_{\mathrm{sabuk}}$ dari Encoder (Skenario B)")
    ax.axhline(params["a_sabuk_maks"], color="crimson", ls="--", lw=1.6,
               label=rf"Ambang Slip = {params['a_sabuk_maks']:.2f} m/s$^2$")
    ax.set_title("3. Skenario B: Encoder Mendeteksi Ambang Slip Terlampaui", fontsize=10.5)
    ax.set_xlabel("Waktu t (s)")
    ax.set_ylabel(r"Percepatan Sabuk (m/s$^2$)")
    ax.set_ylim(-0.5, 10.5)
    ax.legend(loc="upper right", fontsize=8.5)

    # Panel 4: Galat Pengukuran Kecepatan (Efek Kuantisasi + Bias Sabuk)
    ax = axes[1, 1]
    ax.plot(enc_a["t_s"], enc_a["galat_v"] * 1000.0, "o-", ms=3.0, lw=1.2, color="#6a1b9a", label="Galat v_ukur - v_aktual (mm/s)")
    ax.axhline(0.0, color="black", ls=":", lw=1.2)
    ax.set_title("4. Galat Bacaan Kecepatan (Kuantisasi + Bias Sabuk)", fontsize=10.5)
    ax.set_xlabel("Waktu t (s)")
    ax.set_ylabel("Galat Kecepatan (mm/s)")
    ax.legend(loc="lower left", fontsize=8.5)

    if save_path:
        plt.savefig(save_path, dpi=150)
        print(f"[OK] Grafik Encoder Sabuk tersimpan di: {save_path}")
    if show:
        plt.show()
    else:
        plt.close(fig)


def jalankan_simulasi_encoder(tampilkan_plot=True, simpan_file=True, output_dir=None):
    if output_dir is None:
        output_dir = os.path.dirname(os.path.abspath(__file__))

    data = jalankan_simulasi_utama(tampilkan_plot=False, simpan_file=False, output_dir=output_dir)
    params = data["params"]
    enc_a = simulasi_pembacaan_encoder(data["res_a"], params)
    enc_b = simulasi_pembacaan_encoder(data["res_b"], params)

    rmse_a_mms = np.sqrt(np.mean(enc_a["galat_v"] ** 2)) * 1000.0
    t_deteksi_b = enc_b["t_s"][enc_b["alarm_slip"]]

    print("\n" + "=" * 66)
    print("RINGKASAN SIMULASI ROTARY ENCODER KECEPATAN SABUK (600 PPR)")
    print("=" * 66)
    print(f"Resolusi kecepatan (1 count) : {enc_a['delta_v_min']*1000:.2f} mm/s")
    print(f"RMSE bacaan Skenario A       : {rmse_a_mms:.2f} mm/s")
    print(f"Status alarm slip Skenario A : {'TERDETEKSI' if np.any(enc_a['alarm_slip']) else 'AMAN (tidak ada slip)'}")
    print(f"Status alarm slip Skenario B : TERDETEKSI pada t = {t_deteksi_b[0]:.2f} s - {t_deteksi_b[-1]:.2f} s")
    print("=" * 66)

    grafik_path = os.path.join(output_dir, "grafik_encoder_sabuk.png") if simpan_file else None
    plot_encoder_sabuk(enc_a, enc_b, params, save_path=grafik_path, show=tampilkan_plot)
    return {"enc_a": enc_a, "enc_b": enc_b}


if __name__ == "__main__":
    jalankan_simulasi_encoder(tampilkan_plot=True, simpan_file=True)