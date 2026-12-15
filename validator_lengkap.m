% =========================================================================
% VALIDATOR LENGKAP MATLAB: DINAMIKA ROTASI + ROTARY ENCODER (600 PPR)
% Memvalidasi secara independen seluruh nilai keluaran VS Code (Python):
%   1. Dinamika Rotasi Skenario A (v_cm, omega, x_cm, f_s)
%   2. Pembacaan Rotary Encoder Skenario A & B (v_ukur, a_ukur, deteksi slip)
%
% Cara pakai:
%   1. Pastikan file CSV ada di folder yang sama:
%      data_simulasi_kaleng.csv, data_encoder_A.csv, data_encoder_B.csv
%   2. Buka file ini di MATLAB lalu klik 'Run'.
% =========================================================================
clear; clc; close all;

% -------------------------------------------------------------------------
% 1. PARAMETER FISIS & ENCODER (IDENTIK DENGAN PYTHON)
% -------------------------------------------------------------------------
M = 0.120;          % Massa kaleng kosong (kg)
R = 0.050;          % Jari-jari luar kaleng (m)
beta = 1.0;         % Faktor bentuk silinder berongga tipis
g = 9.8;            % Percepatan gravitasi (m/s^2)
mu_s = 0.35;        % Koefisien gesek statis
L_sabuk = 1.40;     % Panjang efektif sabuk (m)
I_cm = beta * M * R^2;
a_sabuk_maks = mu_s * g * (1 + 1/beta);

% Parameter Rotary Encoder
r_nom = 0.0250;         % Jari-jari nominal roller (m)
tebal_bias = 0.0004;    % Bias ketebalan sabuk (+0.4 mm)
r_akt = r_nom + tebal_bias;
cpr = 2400;             % 600 PPR x 4 (kuadratur)
dt_s = 0.05;            % Sampling 20 Hz

% -------------------------------------------------------------------------
% 2. BACA FILE CSV KELUARAN PYTHON
% -------------------------------------------------------------------------
T_din = readtable('data_simulasi_kaleng.csv');
T_ea  = readtable('data_encoder_A.csv');
T_eb  = readtable('data_encoder_B.csv');

% -------------------------------------------------------------------------
% 3. VALIDASI BAGIAN A: DINAMIKA ROTASI (SKENARIO A)
% -------------------------------------------------------------------------
t = T_din.t;
a_sab_mat = zeros(size(t));
v_sab_mat = zeros(size(t));
for i = 1:length(t)
    ti = t(i);
    if ti < 1.5
        a_sab_mat(i) = 0.40; v_sab_mat(i) = 0.40 * ti;
    elseif ti < 2.5
        a_sab_mat(i) = 0.0;  v_sab_mat(i) = 0.60;
    elseif ti < 3.0
        a_sab_mat(i) = 1.20; v_sab_mat(i) = 0.60 + 1.20 * (ti - 2.5);
    else
        a_sab_mat(i) = 0.0;  v_sab_mat(i) = 1.20;
    end
end

a_cm_mat  = (beta / (1 + beta)) * a_sab_mat;
alpha_mat = a_sab_mat / ((1 + beta) * R);
f_s_mat   = (beta / (1 + beta)) * M * a_sab_mat;

v_cm_mat  = cumtrapz(t, a_cm_mat);
omega_mat = cumtrapz(t, alpha_mat);
x_cm_mat  = cumtrapz(t, v_cm_mat);

err_vcm   = max(abs(T_din.v_cm - v_cm_mat));
err_omega = max(abs(T_din.omega - omega_mat));
err_xcm   = max(abs(T_din.x_cm - x_cm_mat));
err_fs    = max(abs(T_din.f_gesek - f_s_mat));

% -------------------------------------------------------------------------
% 4. VALIDASI BAGIAN B: ROTARY ENCODER (SKENARIO A & B)
% -------------------------------------------------------------------------
% Skenario A pada grid waktu t
theta_rol_A = cumtrapz(t, v_sab_mat / r_akt);
idx_sA = 1:round(dt_s / (t(2) - t(1))):length(t);
t_sA = t(idx_sA);
sudut_per_count = 2 * pi / cpr;
counts_A = floor(theta_rol_A(idx_sA) / sudut_per_count);
dcounts_A = [0; diff(counts_A)];
v_ukur_A_mat = (dcounts_A * sudut_per_count / dt_s) * r_nom;
a_ukur_A_mat = [0; diff(v_ukur_A_mat) / dt_s];

err_enc_vA = max(abs(T_ea.v_ukur - v_ukur_A_mat));
err_enc_aA = max(abs(T_ea.a_ukur - a_ukur_A_mat));
rmse_enc_A_mms = sqrt(mean((v_ukur_A_mat - v_sab_mat(idx_sA)).^2)) * 1000;

% Skenario B (t = 0 -> 2.0 s, dt = 0.001 s)
t_B = (0:0.001:2.0)';
v_sab_B = min(9.00 * t_B, 1.35);
theta_rol_B = cumtrapz(t_B, v_sab_B / r_akt);
idx_sB = 1:round(dt_s / 0.001):length(t_B);
t_sB = t_B(idx_sB);
counts_B = floor(theta_rol_B(idx_sB) / sudut_per_count);
dcounts_B = [0; diff(counts_B)];
v_ukur_B_mat = (dcounts_B * sudut_per_count / dt_s) * r_nom;
a_ukur_B_mat = [0; diff(v_ukur_B_mat) / dt_s];

err_enc_aB = max(abs(T_eb.a_ukur - a_ukur_B_mat));
t_slip_det = t_sB(a_ukur_B_mat > a_sabuk_maks);

% -------------------------------------------------------------------------
% 5. CETAK RINGKASAN VALIDASI KE COMMAND WINDOW
% -------------------------------------------------------------------------
fprintf('=================================================================\n');
fprintf('VALIDASI LENGKAP MATLAB vs PYTHON (DINAMIKA ROTASI + ENCODER)\n');
fprintf('=================================================================\n');
fprintf('[1] DINAMIKA ROTASI SKENARIO A (I_cm = %.4e kg m^2):\n', I_cm);
fprintf('    v_cm akhir  : MATLAB %.4f m/s   | Python %.4f m/s   | Maks galat: %.2e\n', v_cm_mat(end), T_din.v_cm(end), err_vcm);
fprintf('    omega akhir : MATLAB %.4f rad/s | Python %.4f rad/s | Maks galat: %.2e\n', omega_mat(end), T_din.omega(end), err_omega);
fprintf('    x_cm akhir  : MATLAB %.4f m     | Python %.4f m     | Maks galat: %.2e\n', x_cm_mat(end), T_din.x_cm(end), err_xcm);
fprintf('    Maks galat gaya gesek f_s: %.2e N\n', err_fs);
fprintf('-----------------------------------------------------------------\n');
fprintf('[2] ROTARY ENCODER 600 PPR (2400 CPR, r_nom = 2.5 cm):\n');
fprintf('    Maks galat v_ukur (A)    : %.2e m/s\n', err_enc_vA);
fprintf('    Maks galat a_ukur (A)    : %.2e m/s^2\n', err_enc_aA);
fprintf('    RMSE encoder (A)         : %.2f mm/s\n', rmse_enc_A_mms);
fprintf('    Maks galat a_ukur (B)    : %.2e m/s^2\n', err_enc_aB);
fprintf('    Deteksi slip Skenario B  : t = %.2f s - %.2f s\n', t_slip_det(1), t_slip_det(end));
fprintf('=================================================================\n');

% -------------------------------------------------------------------------
% 6. GRAFIK VALIDASI MATLAB vs PYTHON
% -------------------------------------------------------------------------
figure('Name', 'Validasi Lengkap MATLAB vs Python', 'Position', [80, 80, 1080, 660]);

subplot(2,2,1);
plot(t, T_din.v_cm, 'b-', 'LineWidth', 2); hold on;
plot(t, v_cm_mat, 'r--', 'LineWidth', 1.8);
title('Validasi Dinamika: Kecepatan v_{cm}');
xlabel('Waktu t (s)'); ylabel('v_{cm} (m/s)');
legend('Python', 'MATLAB', 'Location', 'northwest'); grid on;

subplot(2,2,2);
plot(t, T_din.omega, 'b-', 'LineWidth', 2); hold on;
plot(t, omega_mat, 'r--', 'LineWidth', 1.8);
title('Validasi Dinamika: Kecepatan Sudut \omega');
xlabel('Waktu t (s)'); ylabel('\omega (rad/s)');
legend('Python', 'MATLAB', 'Location', 'northwest'); grid on;

subplot(2,2,3);
stairs(T_ea.t_s, T_ea.v_ukur, 'b-', 'LineWidth', 1.8); hold on;
stairs(t_sA, v_ukur_A_mat, 'r--', 'LineWidth', 1.6);
title('Validasi Encoder (A): Kecepatan Terukur');
xlabel('Waktu t (s)'); ylabel('v_{ukur} (m/s)');
legend('Python', 'MATLAB', 'Location', 'northwest'); grid on;

subplot(2,2,4);
stairs(T_eb.t_s, T_eb.a_ukur, 'b-', 'LineWidth', 1.8); hold on;
stairs(t_sB, a_ukur_B_mat, 'r--', 'LineWidth', 1.6);
yline(a_sabuk_maks, 'k--', 'Batas Slip 6.86 m/s^2');
title('Validasi Encoder (B): Deteksi Ambang Slip');
xlabel('Waktu t (s)'); ylabel('a_{ukur} (m/s^2)');
legend('Python', 'MATLAB', 'Location', 'northeast'); grid on;
