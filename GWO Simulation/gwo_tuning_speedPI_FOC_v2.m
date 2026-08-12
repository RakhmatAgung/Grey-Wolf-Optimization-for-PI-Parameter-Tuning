%% ========================================================================
%  GWO TUNING - SPEED PI CONTROLLER FOC (Sensorless)
%  Model   : FOCsimulation.slx  (TI MotorControl Blockset)
%  Motor   : TelcoMotion DT4260-24-055-04H-TI
%  Target  : DRV8312 + TMS320F28035 (via Embedded Coder, model terpisah)
%  ========================================================================
%  Catatan penting hasil inspeksi model:
%   - Gain PI speed BUKAN variabel tunggal, tapi field struct:
%         PI_params.Kp_speed   dan   PI_params.Ki_speed
%     Struct ini dibuat oleh Motor_script.m via mcb.internal.SetControllerParameters
%   - Logging hasil simulasi lewat blok "To Workspace1" -> variabel simout
%     (format Structure). simout.signals.values adalah matrix Nx8, kolom:
%         1 = SpeedRef   2 = SpeedMeas   3 = Id_ref   4 = Iq_ref
%         5 = Id_meas    6 = Iq_meas     7 = Vd       8 = Vq
%     Semua dalam Per-Unit (PU), bukan RPM langsung.
%   - Sample time speed loop: Ts_speed = 30*Ts = 1 ms (1 kHz)
%   - StopTime default model = 12 s (bisa dipersingkat untuk mempercepat tuning)
%  ========================================================================

clear; clc; close all;

%% ============================ KONFIGURASI ==============================
model_name  = 'FOCsimulation';   % nama file .slx tanpa ekstensi
config_script = 'Motor_script';  % script yang mengisi PI_params, Ts_speed, dll

stop_time   = '4';                 % dipersingkat dari 12s -> 4s (hasil verifikasi
                                    % manual: profil referensi cuma 1 step, 0.1->0.8 PU
                                    % di t=1s, settling ~t=2s, konstan setelahnya).
                                    % GANTI KEMBALI ke '12' kalau ternyata ada step
                                    % referensi tambahan setelah t=4s yang perlu diuji.

% Parameter GWO
n_wolves  = 20;
max_iter  = 50;
dim       = 2;   % [Kp_speed, Ki_speed]

% Penalti
PENALTY_UNSTABLE    = 1e6;
MAX_OVERSHOOT_RATIO = 0.3;   % 30% dari referensi (dalam PU)

% Paralelisasi (Parallel Computing Toolbox)
use_parallel = true;   % set false untuk kembali ke mode serial (debugging)

%% ======================= JALANKAN CONFIG SCRIPT DULU =====================
% WAJIB: PI_params, Ts, Ts_speed, PU_System, dataType, dsb. dibuat di sini.
% Membutuhkan TI Motor Control Blockset (mcb.internal.SetControllerParameters)
% terinstall di MATLAB kamu.
run(config_script);

% FIX: Motor_script.m tidak mendefinisikan variabel "TL" (load torque),
% padahal dipakai oleh blok Constant "No torque" di Motor/Inverter Model.
% Default 0 (no-load) sesuai nama blok. GANTI nilainya kalau eksperimen
% kamu memang butuh torsi beban tertentu (mis. TL = pmsm.T_rated * 0.5).
if ~exist('TL', 'var')
    TL = 0;
    assignin('base', 'TL', TL);
    fprintf('[INFO] Variabel TL tidak ditemukan -> di-set default TL = 0 (no-load).\n');
    fprintf('       Sesuaikan manual kalau butuh kondisi berbeban.\n\n');
end

% Simpan nilai nominal Kp/Ki hasil desain awal (dari SetControllerParameters)
% sebagai acuan untuk menentukan rentang pencarian GWO
Kp_nominal = PI_params.Kp_speed;
Ki_nominal = PI_params.Ki_speed;
fprintf('Nilai PI nominal dari Motor_script.m:\n');
fprintf('  Kp_speed nominal = %.6f\n', Kp_nominal);
fprintf('  Ki_speed nominal = %.6f\n\n', Ki_nominal);

% Batas pencarian Kp dan Ki (default: 0.1x - 5x nilai nominal)
% GANTI rentang ini kalau nilai nominal dirasa kurang representatif
lb = [0.1 * Kp_nominal, 0.1 * Ki_nominal];
ub = [10  * Kp_nominal, 5   * Ki_nominal];   % Kp diperlebar 5x->10x (hasil run
                                              % sebelumnya menempel di batas atas 5x,
                                              % perlu dicek apakah ada Kp lebih baik)
fprintf('Rentang pencarian GWO:\n');
fprintf('  Kp_speed : [%.6f , %.6f]\n', lb(1), ub(1));
fprintf('  Ki_speed : [%.6f , %.6f]\n\n', lb(2), ub(2));

%% ======================= PERSIAPAN SIMULINK =============================
% FastRestart TIDAK dipakai: blok "Flux Observer" & "Speed Measurement" di
% Calculate position and speed punya mask init command yang meng-enable/
% disable blok lain secara dinamis (structural change) -> tidak kompatibel
% dengan FastRestart (error "Cannot change property Enabled ... while
% simulation is running"). Untuk paralelisasi, dipakai parsim (bukan parfor
% manual) karena parfor manual rawan race condition saat >1 worker
% meng-compile model Simulink identik secara bersamaan.

% RESET PAKSA: tutup model kalau sudah ada di memori (state lama dari run
% sebelumnya bisa tersangkut), lalu muat ulang bersih.
if bdIsLoaded(model_name)
    bdclose(model_name);
end
load_system(model_name);
set_param(model_name, 'FastRestart', 'off');   % eksplisit, jaga-jaga

% Buka parallel pool kalau belum ada (dipakai oleh parsim di bawah)
if use_parallel
    pool = gcp('nocreate');
    if isempty(pool)
        pool = parpool;   % pakai profil default (biasanya 'local')
    end
    fprintf('Parallel pool aktif: %d worker\n\n', pool.NumWorkers);
end

%% ============================ INISIALISASI ===============================
wolves = zeros(n_wolves, dim);
for d = 1:dim
    wolves(:, d) = lb(d) + rand(n_wolves, 1) * (ub(d) - lb(d));
end

alpha_pos = zeros(1, dim); alpha_score = inf;
beta_pos  = zeros(1, dim); beta_score  = inf;
delta_pos = zeros(1, dim); delta_score = inf;

convergence_curve = zeros(1, max_iter);

% Bangun SimulationInput SEKALI di luar loop, attach semua variabel model
% yang TIDAK berubah antar iterasi (pmsm, inverter, target, PU_System, Ts,
% Ts_speed, Ts_motor, TL, dataType, dll). Ini menghindari overhead
% TransferBaseWorkspaceVariables yang tadinya terkirim ULANG di SETIAP
% panggilan parsim (50x) padahal isinya sama -> penghematan signifikan.
vars_to_attach = {'pmsm', 'inverter', 'target', 'PU_System', 'Ts', 'Ts_simulink', ...
                   'Ts_motor', 'Ts_inverter', 'Ts_speed', 'dataType', 'TL', ...
                   'T_Ref_openLoop', 'Speed_openLoop_PU', 'Vd_Ref_openLoop_PU', ...
                   'acceleration', 'PWM_frequency', 'T_pwm'};

simIn(1:n_wolves) = Simulink.SimulationInput(model_name);
for i = 1:n_wolves
    for v = 1:numel(vars_to_attach)
        vname = vars_to_attach{v};
        if evalin('base', sprintf('exist(''%s'',''var'')', vname))
            simIn(i) = simIn(i).setVariable(vname, evalin('base', vname));
        end
    end
    simIn(i) = simIn(i).setModelParameter('StopTime', stop_time);
end
fprintf('Variabel model sudah di-attach ke %d SimulationInput (sekali saja, di luar loop).\n\n', n_wolves);

%% ============================ LOOP UTAMA GWO ===============================
fprintf('=== Memulai GWO Tuning Speed PI Controller ===\n');
fprintf('Populasi: %d wolves | Iterasi maksimum: %d\n\n', n_wolves, max_iter);
fprintf('[INFO] Untuk menghentikan proses ini dengan aman kapan saja,\n');
fprintf('       buat file kosong bernama "STOP.txt" di folder ini.\n');
fprintf('       Proses akan berhenti di akhir iterasi yang sedang berjalan\n');
fprintf('       (bukan langsung), dan hasil terbaik sejauh itu tetap disimpan.\n\n');

if exist('STOP.txt', 'file')
    delete('STOP.txt');  % bersihkan sisa STOP.txt dari run sebelumnya
end

iter_selesai = 0;   % dipakai untuk plot konvergensi jika berhenti lebih awal

tic;
for iter = 1:max_iter

    % --- Evaluasi fitness semua wolf ---
    % Dipisah jadi 2 tahap: (1) evaluasi paralel/serial -> kumpulkan semua
    % fitness dulu, baru (2) update alpha/beta/delta secara berurutan.
    %
    % simIn sudah dibangun SEKALI di luar loop (lihat bagian INISIALISASI)
    % dengan semua variabel model non-Kp/Ki sudah ter-attach. Di sini cuma
    % update PI_params (satu-satunya yang berubah tiap iterasi).
    for i = 1:n_wolves
        PI_params_i = PI_params;              % baseline dari client (Motor_script.m)
        PI_params_i.Kp_speed = wolves(i, 1);
        PI_params_i.Ki_speed = wolves(i, 2);
        simIn(i) = simIn(i).setVariable('PI_params', PI_params_i);
    end

    if use_parallel
        simOutArr = parsim(simIn, 'StopOnError', 'off', ...
                            'ShowProgress', 'off', ...
                            'ShowSimulationManager', 'off');
    else
        simOutArr = sim(simIn);
    end

    fitness_all = zeros(n_wolves, 1);
    for i = 1:n_wolves
        fitness_all(i) = local_compute_ITAE(simOutArr(i), stop_time, ...
                              PENALTY_UNSTABLE, MAX_OVERSHOOT_RATIO, wolves(i,:));
    end

    % --- Update alpha/beta/delta (sekuensial) ---
    for i = 1:n_wolves
        fitness = fitness_all(i);

        if fitness < alpha_score
            delta_score = beta_score;   delta_pos = beta_pos;
            beta_score  = alpha_score;  beta_pos  = alpha_pos;
            alpha_score = fitness;      alpha_pos = wolves(i, :);
        elseif fitness < beta_score
            delta_score = beta_score;   delta_pos = beta_pos;
            beta_score  = fitness;      beta_pos  = wolves(i, :);
        elseif fitness < delta_score
            delta_score = fitness;      delta_pos = wolves(i, :);
        end
    end

    a = 2 - iter * (2 / max_iter);

    for i = 1:n_wolves
        for d = 1:dim
            r1 = rand(); r2 = rand();
            A1 = 2*a*r1 - a;  C1 = 2*r2;
            D_alpha = abs(C1 * alpha_pos(d) - wolves(i, d));
            X1 = alpha_pos(d) - A1 * D_alpha;

            r1 = rand(); r2 = rand();
            A2 = 2*a*r1 - a;  C2 = 2*r2;
            D_beta = abs(C2 * beta_pos(d) - wolves(i, d));
            X2 = beta_pos(d) - A2 * D_beta;

            r1 = rand(); r2 = rand();
            A3 = 2*a*r1 - a;  C3 = 2*r2;
            D_delta = abs(C3 * delta_pos(d) - wolves(i, d));
            X3 = delta_pos(d) - A3 * D_delta;

            wolves(i, d) = (X1 + X2 + X3) / 3;
            wolves(i, d) = max(lb(d), min(ub(d), wolves(i, d)));
        end
    end

    convergence_curve(iter) = alpha_score;
    iter_selesai = iter;

    fprintf('Iterasi %3d/%d | Best ITAE = %.6f | Kp_speed = %.6f | Ki_speed = %.6f\n', ...
             iter, max_iter, alpha_score, alpha_pos(1), alpha_pos(2));

    if exist('STOP.txt', 'file')
        fprintf('\n[STOP] File STOP.txt terdeteksi -> menghentikan tuning setelah iterasi %d.\n', iter);
        delete('STOP.txt');
        break;
    end
end
elapsed = toc;

%% ============================ HASIL AKHIR ===============================
% (FastRestart tidak pernah diaktifkan untuk model ini, jadi tidak perlu di-off-kan)

fprintf('\n=== Tuning Selesai (%.1f menit, %d/%d iterasi) ===\n', ...
         elapsed/60, iter_selesai, max_iter);
fprintf('Kp_speed optimal : %.6f  (nominal: %.6f)\n', alpha_pos(1), Kp_nominal);
fprintf('Ki_speed optimal : %.6f  (nominal: %.6f)\n', alpha_pos(2), Ki_nominal);
fprintf('Best ITAE        : %.6f\n', alpha_score);

figure;
plot(1:iter_selesai, convergence_curve(1:iter_selesai), 'LineWidth', 1.5);
xlabel('Iteration'); ylabel('Best ITAE');
title('GWO Convergence Curve - Speed PI Controller (Sensorless FOC)');
grid on;

convergence_curve = convergence_curve(1:iter_selesai);
save('hasil_tuning_GWO.mat', 'alpha_pos', 'alpha_score', 'convergence_curve', ...
     'Kp_nominal', 'Ki_nominal', 'iter_selesai');
fprintf('\nHasil disimpan di hasil_tuning_GWO.mat\n');

%% ==================== TERAPKAN HASIL KE MODEL (opsional) ==================
% Jalankan bagian ini untuk melihat step response dgn Kp/Ki hasil tuning
% PI_params.Kp_speed = alpha_pos(1);
% PI_params.Ki_speed = alpha_pos(2);
% sim(model_name, 'StopTime', stop_time, 'SrcWorkspace', 'base');

%% ===================== FUNGSI PEMROSESAN HASIL SIMULASI ====================
function ITAE = local_compute_ITAE(simOut, stop_time, PENALTY_UNSTABLE, ...
                                    MAX_OVERSHOOT_RATIO, params)
    % simOut di sini adalah salah satu elemen array Simulink.SimulationOutput
    % hasil parsim/sim(simIn array). parsim (dengan StopOnError='off') tidak
    % melempar exception ke client kalau 1 run gagal -> errornya tersimpan
    % di simOut.ErrorMessage, jadi kita cek itu dulu.

    if ~isempty(simOut.ErrorMessage)
        fprintf('   [WARNING] Simulasi gagal untuk Kp=%.5f, Ki=%.5f\n', params(1), params(2));
        fprintf('   --- Detail error ---\n');
        fprintf('   %s\n', simOut.ErrorMessage);
        fprintf('   --------------------\n');
        ITAE = PENALTY_UNSTABLE;
        return;
    end

    try
        simout = simOut.get('simout');   % struct dari To Workspace1
        vals   = simout.signals.values;  % Nx8 matrix

        if isempty(simout.time)
            t = linspace(0, str2double(stop_time), size(vals,1))';
        else
            t = simout.time;
        end

        speed_ref    = vals(:, 1);       % kolom 1 = SpeedRef (PU)
        speed_actual = vals(:, 2);       % kolom 2 = SpeedMeas (PU)

        e = speed_ref - speed_actual;

        if any(isnan(speed_actual)) || any(isinf(speed_actual))
            ITAE = PENALTY_UNSTABLE;
            return;
        end

        ITAE = trapz(t, t .* abs(e));

        % Penalti overshoot berlebih (dievaluasi per-segmen naif: global max)
        ref_final = speed_ref(end);
        if abs(ref_final) > 1e-6
            overshoot = (max(speed_actual) - ref_final) / abs(ref_final);
            if overshoot > MAX_OVERSHOOT_RATIO
                ITAE = ITAE + PENALTY_UNSTABLE * 0.1 * overshoot;
            end
        end

    catch ME
        fprintf('   [WARNING] Gagal memproses hasil untuk Kp=%.5f, Ki=%.5f: %s\n', ...
                 params(1), params(2), ME.message);
        ITAE = PENALTY_UNSTABLE;
    end
end
