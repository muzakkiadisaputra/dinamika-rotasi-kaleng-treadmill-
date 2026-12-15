[readme.md](https://github.com/user-attachments/files/36354109/readme.md)
# Analisis Dinamika Rotasi Kaleng Silinder Berongga pada Sabuk Treadmill dan Deteksi Ambang Slip Menggunakan Rotary Encoder

Studi kasus mata kuliah **Fisika Terapan** — Departemen Teknik Instrumentasi, Fakultas Vokasi, Institut Teknologi Sepuluh Nopember (ITS), Surabaya.

## Penulis
- **Muzakki Adi Saputra** — Departemen Teknik Instrumentasi, Fakultas Vokasi ITS (`jeki55703@gmail.com`)
- **Muhammad Arif Albukhori** — Departemen Teknik Instrumentasi, Fakultas Vokasi ITS

---

## Ringkasan Proyek
Repositori ini berisi pemodelan matematis, simulasi numerik (Python), validasi silang independen (MATLAB), visualisasi grafik (Gnuplot), dan naskah artikel ilmiah (LaTeX & PDF) mengenai gerak menggelinding **kaleng silinder berongga berdinding tipis** ($\beta = 1{,}0$, $M = 0{,}120\text{ kg}$, $R = 0{,}050\text{ m}$, $I_{\text{cm}} = 3{,}0000 \times 10^{-4}\text{ kg m}^2$) di atas sabuk *treadmill* ($L_{\text{sabuk}} = 1{,}40\text{ m}$).

Dua skenario utama yang diuji:
1. **Skenario A (Tanpa Slip Bertingkat, $0 \to 4{,}00\text{ s}$):** Profil kecepatan sabuk GLBB–GLB bertingkat di bawah batas slip $a_{\text{sabuk,maks}} = 6{,}86\text{ m/s}^2$. Energi kinetik akhir $K_{\text{tot}} = 0{,}04320\text{ J}$ terbagi seimbang $50{,}0\%$ translasi dan $50{,}0\%$ rotasi tanpa disipasi energi.
2. **Skenario B (Pemicuan Slip Ekstrem, $0 \to 2{,}00\text{ s}$):** Percepatan sabuk $9{,}00\text{ m/s}^2$ selama $0 \to 0{,}15\text{ s}$ memicu slip selama $0{,}276\text{ s}$ dengan disipasi energi sebesar $0{,}02491\text{ J}$ ($\approx 31{,}3\%$ dari usaha total sabuk).
3. **Instrumentasi (*Rotary Encoder* $600\text{ PPR}$ / $2400\text{ CPR}$, $20\text{ Hz}$):** Pengukuran kecepatan sabuk pada poros rol ($r_{\text{nom}} = 0{,}0250\text{ m}$, bias ketebalan sabuk $+0{,}4\text{ mm}$) menghasilkan RMSE $20{,}87\text{ mm/s}$ pada Skenario A dan mendeteksi ambang slip pada selang $t = 0{,}10\text{--}0{,}15\text{ s}$ di Skenario B.

---

## Struktur Repositori
```text
.
├── README.md
├── python/         # Skrip simulasi Python, animasi, dan ekspor CSV
├── data/           # Data hasil simulasi (.csv) untuk MATLAB dan Gnuplot
├── matlab/         # Skrip validasi silang independen (validator_lengkap.m)
├── gnuplot/        # Skrip plotting grafik resolusi tinggi (.gp / .txt)
└── paper/          # Naskah LaTeX (laporan_kaleng_treadmill.tex), PDF, dan gambar
```

---

## Cara Menjalankan Ulang (*Reproducibility*)

### 1. Simulasi Python (VS Code / Terminal)
Pastikan pustaka `numpy` dan `matplotlib` sudah terpasang (`pip install numpy matplotlib`), lalu jalankan skrip di folder `python/`:
```bash
python simulasi_kaleng_bagian1.py
python simulasi_kaleng_ekstensi_lengkap.py
python simulasi_encoder_sabuk.py
```
Untuk mengekspor ulang seluruh berkas `.csv`:
```bash
python ekspor_semua_gnuplot.py
python ekspor_encoder_csv.py
```

### 2. Validasi Silang MATLAB
Salin atau buka berkas `validator_lengkap.m` di folder yang sama dengan berkas `.csv` (`data_simulasi_kaleng.csv`, `data_encoder_A.csv`, `data_encoder_B.csv`), lalu jalankan:
```matlab
validator_lengkap
```

### 3. Visualisasi Gnuplot
Jalankan skrip Gnuplot pada folder yang berisi berkas `.csv`:
```bash
gnuplot semua_grafik_gnuplot.txt
gnuplot plot_encoder_gnuplot.txt
```

### 4. Kompilasi Naskah LaTeX
Buka `laporan_kaleng_treadmill.tex` bersama lima berkas gambar (`animasi_kaleng_treadmill.jpg`, `gnuplot_bagian1.png`, `gnuplot_ekstensi.png`, `gnuplot_encoder_sabuk.png`, `matlab_validasi.png`) di Overleaf atau kompilasi lokal:
```bash
pdflatex laporan_kaleng_treadmill.tex
```

---

## Referensi Utama
- Radhy, A. *Modul Fisika Terapan — Part 1: Dinamika Rotasi (Pusat Massa, Torsi, Momen Inersia, dan Energi Rotasi)*, Edisi 1.0; Departemen Teknik Instrumentasi, Fakultas Vokasi ITS: Surabaya, Indonesia, 2026.
