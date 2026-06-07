% =========================================================================
% run_sil_test.m  —  SIL Verification (Software-in-the-Loop)
% שלב 4.3: גנרציית אותות עם Phased Array Toolbox → MIL ref → SIL (Codegen)
%           → השוואה מספרית → בדיקת דרישות → יצירת קוד C
% =========================================================================
clear; clc; close all;
fprintf('=== SIL Test — AcousticTracker ===\n\n');

work_dir = fileparts(mfilename('fullpath'));
cd(work_dir);

% =========================================================================
%  A. פרמטרים
% =========================================================================
fs       = 16000;
c        = 343;
N        = 512;
f0       = 550;           % תדר שם רחפן
d        = c / (2*1200);  % 0.14292 m
Ts_frame = N / fs;        % 0.032 s
t_sim    = 0 : Ts_frame : 2.0 - Ts_frame;
n_frames = length(t_sim);

pf = @(x) char(x*9989 + ~x*10060);   % ✅ / ❌

% =========================================================================
%  B. גנרציית אותות — Phased Array System Toolbox
%     phased.Platform : קינמטיקת רחפן (מסלול עם מהירות קבועה)
%     rangeangle      : מרחק + זוויות ground-truth
%     TDoA near-field : השהיות מדויקות לכל מיקרופון לפי גיאומטריה
%
%  הערה על phased.FreeSpace:
%  FreeSpace מיועד לאותות RF narrow-band ומפעיל פאזה לפי OperatingFrequency
%  (f0), אבל GeometrySolverSys מחלק בתדר Doppler (f_d). המנה f0/f_d
%  לא מתבטלת בחישוב הגובה ← שגיאה שיטתית של ~5-10° ב-elevation.
%  הפתרון: TDoA near-field ישיר + f_d → פאזה = 2π·f_d·τ בדיוק.
% =========================================================================
fprintf('B. גנרציית אותות — Phased Array Toolbox...\n');

% מיקומי מיקרופונים [3×4] — מערך צלב
mic_pos = [ d/2, -d/2,  0,    0;
             0,    0,   d/2, -d/2;
             0,    0,    0,    0];

% מיקום התחלתי מותאם: לאחר צעד ראשון pos=[30,-20,25]
v0 = [-20; 15; 0];
p0 = [ 30; -20; 25];
drone = phased.Platform('InitialPosition', p0 - v0*Ts_frame, ...
                        'Velocity',        v0);

% הקצאה
sig_xp_data   = zeros(N, n_frames);
sig_xm_data   = zeros(N, n_frames);
sig_yp_data   = zeros(N, n_frames);
sig_ym_data   = zeros(N, n_frames);
f_est_data    = zeros(1, n_frames);
az_true_data  = zeros(1, n_frames);
el_true_data  = zeros(1, n_frames);
rng_true_data = zeros(1, n_frames);

n_buf = (0:N-1)' / fs;

for k = 1:n_frames
    % קידום פלטפורמה (phased.Platform)
    [pos_k, vel_k] = drone(Ts_frame);

    % זוויות + מרחק ground-truth (rangeangle)
    [R_k, ang_k]     = rangeangle(pos_k);   % ang_k = [az; el] [deg]
    az_true_data(k)  = ang_k(1);
    el_true_data(k)  = ang_k(2);
    rng_true_data(k) = R_k;

    % תדר Doppler (נזין למודל כ-f_est_ws)
    v_r           = dot(vel_k, pos_k / R_k);
    f_d           = f0 * c / (c + v_r);
    f_est_data(k) = f_d;

    % TDoA near-field מדויק לכל מיקרופון ← πחזה = 2π·f_d·τ (מתאים ל-GeometrySolverSys)
    tau_xp = (norm(pos_k - mic_pos(:,1)) - R_k) / c;
    tau_xm = (norm(pos_k - mic_pos(:,2)) - R_k) / c;
    tau_yp = (norm(pos_k - mic_pos(:,3)) - R_k) / c;
    tau_ym = (norm(pos_k - mic_pos(:,4)) - R_k) / c;

    noise = 5*sin(2*pi*45*n_buf) + 3*randn(N,1);

    sig_xp_data(:,k) = 10*sin(2*pi*f_d*(n_buf + tau_xp)) + noise;
    sig_xm_data(:,k) = 10*sin(2*pi*f_d*(n_buf + tau_xm)) + noise;
    sig_yp_data(:,k) = 10*sin(2*pi*f_d*(n_buf + tau_yp)) + noise;
    sig_ym_data(:,k) = 10*sin(2*pi*f_d*(n_buf + tau_ym)) + noise;
end
fprintf('✅ %d פריימים נוצרו (phased.Platform + near-field TDoA)\n\n', n_frames);

% =========================================================================
%  C. Timeseries לסימולינק
% =========================================================================
sig_xp   = timeseries(sig_xp_data',  t_sim');
sig_xm   = timeseries(sig_xm_data',  t_sim');
sig_yp   = timeseries(sig_yp_data',  t_sim');
sig_ym   = timeseries(sig_ym_data',  t_sim');
f_est_ws = timeseries(f_est_data',   t_sim');

simIn = Simulink.SimulationInput('AcousticTracker');
simIn = simIn.setVariable('sig_xp',   sig_xp);
simIn = simIn.setVariable('sig_xm',   sig_xm);
simIn = simIn.setVariable('sig_yp',   sig_yp);
simIn = simIn.setVariable('sig_ym',   sig_ym);
simIn = simIn.setVariable('f_est_ws', f_est_ws);

% =========================================================================
%  D. MIL Reference — Interpreted execution
% =========================================================================
fprintf('D. MIL Reference (Interpreted execution)...\n');
load_system('AcousticTracker');

sys_blks = {'Mic_MicXP','Mic_MicXM','Mic_MicYP','Mic_MicYM','GeoSolver','Kalman'};
for i = 1:numel(sys_blks)
    set_param(['AcousticTracker/' sys_blks{i}], 'SimulateUsing','Interpreted execution');
end

out_mil = sim(simIn);
t_out   = out_mil.tout;
az_mil  = squeeze(out_mil.sim_azimuth);
el_mil  = squeeze(out_mil.sim_elevation);
rng_mil = squeeze(out_mil.sim_range);
fprintf('✅ MIL: %d נקודות זמן\n\n', length(t_out));

% =========================================================================
%  E. SIL — Code generation (קמפול ל-MEX)
%     הערה: הקמפול הראשון לוקח ~30-60 שניות
% =========================================================================
fprintf('E. SIL — Code generation (קמפול ראשוני ~30s)...\n');
for i = 1:numel(sys_blks)
    set_param(['AcousticTracker/' sys_blks{i}], 'SimulateUsing','Code generation');
end

out_sil = sim(simIn);
az_sil  = squeeze(out_sil.sim_azimuth);
el_sil  = squeeze(out_sil.sim_elevation);
rng_sil = squeeze(out_sil.sim_range);
fprintf('✅ SIL: %d נקודות זמן\n\n', length(out_sil.tout));

% החזר ל-Interpreted לשימוש עתידי
for i = 1:numel(sys_blks)
    set_param(['AcousticTracker/' sys_blks{i}], 'SimulateUsing','Interpreted execution');
end

% =========================================================================
%  F. השוואה מספרית MIL ↔ SIL
%     הבדל אפס = הקוד שנוצר זהה לאינטרפרטציה
% =========================================================================
fprintf('F. השוואה מספרית MIL ↔ SIL...\n');
tol = 1e-3;   % סף סינגל-פרסיזן סביר
d_az  = max(abs(az_mil  - az_sil));
d_el  = max(abs(el_mil  - el_sil));
d_rng = max(abs(rng_mil - rng_sil));

fprintf('  max|MIL-SIL|  אזימוט  = %.2e  %s\n', d_az,  pf(d_az  < tol));
fprintf('  max|MIL-SIL|  הגבהה   = %.2e  %s\n', d_el,  pf(d_el  < tol));
fprintf('  max|MIL-SIL|  מרחק    = %.2e  %s\n', d_rng, pf(d_rng < tol));
sil_match = d_az<tol && d_el<tol && d_rng<tol;
if sil_match
    fprintf('  ✅ MIL=SIL — הקוד שנוצר זהה לסימולציה\n\n');
else
    fprintf('  ⚠️  הבדל בין MIL ל-SIL — בדוק יישום\n\n');
end

% =========================================================================
%  G. בדיקת דרישות על פלט SIL
% =========================================================================
fprintf('G. בדיקת דרישות (SIL output)...\n');
az_ref   = interp1(t_sim', az_true_data',  t_out, 'linear','extrap');
el_ref   = interp1(t_sim', el_true_data',  t_out, 'linear','extrap');
rng_ref  = interp1(t_sim', rng_true_data', t_out, 'linear','extrap');

idx     = find(t_out >= 0.2);
rms_az  = rms(az_sil(idx)  - az_ref(idx));
rms_el  = rms(el_sil(idx)  - el_ref(idx));
rms_rng = rms(rng_sil(idx) - rng_ref(idx));
upd_hz  = 1 / mean(diff(t_out));

fprintf('\n%-32s  %9s  %8s  %6s\n','מדד','תוצאה','דרישה','סטטוס');
fprintf('%s\n', repmat('-',1,62));
fprintf('%-32s  %8.3f°  %8s  %s\n','שגיאת אזימוט RMS',  rms_az,  '≤ 2°',   pf(rms_az<=2));
fprintf('%-32s  %8.3f°  %8s  %s\n','שגיאת הגבהה RMS',   rms_el,  '≤ 2°',   pf(rms_el<=2));
fprintf('%-32s  %8.2f m  %8s  %s\n','שגיאת מרחק RMS',    rms_rng, '≤ 1 m',  pf(rms_rng<=1));
fprintf('%-32s  %7.1f Hz  %7s  %s\n','קצב עדכון',        upd_hz,  '≥10 Hz', pf(upd_hz>=10));
fprintf('%s\n', repmat('-',1,62));

all_pass = rms_az<=2 && rms_el<=2 && rms_rng<=1 && upd_hz>=10;
if all_pass
    fprintf('\n✅ SIL PASS — ניתן להמשיך ליצירת קוד C\n\n');
else
    fprintf('\n❌ SIL FAIL\n\n');
end

% =========================================================================
%  H. יצירת קוד C — Embedded Coder (ert.tlc)
% =========================================================================
fprintf('H. יצירת קוד C למטרה משובצת...\n');
try
    % הגדרת מטרת ERT (Embedded Real-Time) ליצירת C נקי
    set_param('AcousticTracker','SystemTargetFile','ert.tlc');
    set_param('AcousticTracker','TargetLang','C');
    set_param('AcousticTracker','GenerateSampleERTMain','on');
    set_param('AcousticTracker','SupportNonFinite','off');  % אין inf/nan לESP32
    set_param('AcousticTracker','GenCodeOnly','on');        % ייצר קוד בלבד, ללא קמפול (nmake)

    slbuild('AcousticTracker');

    code_dir = fullfile(work_dir,'AcousticTracker_ert_rtw');
    c_files  = dir(fullfile(code_dir,'*.c'));
    h_files  = dir(fullfile(code_dir,'*.h'));
    fprintf('✅ קוד C נוצר: %s\n', code_dir);
    fprintf('   קבצי .c: %d   קבצי .h: %d\n\n', numel(c_files), numel(h_files));
catch ME
    % גיבוי: GRT target (Simulink Coder בלבד, ללא Embedded Coder)
    fprintf('   ert.tlc לא זמין (%s)\n   מנסה grt.tlc...\n', ME.message);
    try
        set_param('AcousticTracker','SystemTargetFile','grt.tlc');
        set_param('AcousticTracker','GenCodeOnly','on');
        slbuild('AcousticTracker');
        fprintf('✅ קוד C (GRT) נוצר\n\n');
    catch ME2
        fprintf('⚠️  slbuild נכשל: %s\n', ME2.message);
        fprintf('   נדרש: Simulink Coder / Embedded Coder\n\n');
    end
end

% =========================================================================
%  I. גרפים
% =========================================================================
figure('Name','SIL Results','Position',[50 50 1100 700],'NumberTitle','off');

subplot(2,2,1);
plot(t_out, az_ref, 'k--','LineWidth',1.5,'DisplayName','Ground Truth'); hold on;
plot(t_out, az_mil, 'b:',  'LineWidth',1.2,'DisplayName','MIL');
plot(t_out, az_sil, 'r-',  'LineWidth',1.0,'DisplayName','SIL');
xline(0.2,'m:','Transient'); grid on;
xlabel('זמן (s)'); ylabel('אזימוט (°)');
title(sprintf('אזימוט | SIL RMS=%.2f°', rms_az));
legend('Location','best');

subplot(2,2,2);
plot(t_out, el_ref, 'k--','LineWidth',1.5,'DisplayName','Ground Truth'); hold on;
plot(t_out, el_mil, 'b:',  'LineWidth',1.2,'DisplayName','MIL');
plot(t_out, el_sil, 'r-',  'LineWidth',1.0,'DisplayName','SIL');
xline(0.2,'m:','Transient'); grid on;
xlabel('זמן (s)'); ylabel('הגבהה (°)');
title(sprintf('הגבהה | SIL RMS=%.2f°', rms_el));
legend('Location','best');

subplot(2,2,3);
plot(t_out, rng_ref, 'k--','LineWidth',1.5,'DisplayName','Ground Truth'); hold on;
plot(t_out, rng_mil, 'b:',  'LineWidth',1.2,'DisplayName','MIL');
plot(t_out, rng_sil, 'r:',  'LineWidth',1.2,'DisplayName','SIL');
xline(0.2,'m:','Transient'); grid on;
xlabel('זמן (s)'); ylabel('מרחק (m)');
title(sprintf('מרחק | SIL RMS=%.2f m', rms_rng));
legend('Location','best');

subplot(2,2,4);
plot(t_out(idx), az_sil(idx)-az_mil(idx),  'b','LineWidth',1,'DisplayName','Δאזימוט');  hold on;
plot(t_out(idx), el_sil(idx)-el_mil(idx),  'g','LineWidth',1,'DisplayName','Δהגבהה');
plot(t_out(idx), rng_sil(idx)-rng_mil(idx),'m','LineWidth',1,'DisplayName','Δמרחק');
yline( 1e-3,'r--'); yline(-1e-3,'r--');
grid on; xlabel('זמן (s)'); ylabel('SIL − MIL');
title('הפרש SIL↔MIL (±1e-3 = ✅)');
legend('Location','best');

sgtitle(sprintf('SIL Verification | Az=%.2f° | El=%.2f° | Rng=%.2f m | MIL=SIL:%s | Req:%s', ...
    rms_az, rms_el, rms_rng, ...
    char(sil_match*9989 + ~sil_match*10060), ...
    char(all_pass*9989  + ~all_pass*10060)), ...
    'FontSize',12,'FontWeight','bold');
