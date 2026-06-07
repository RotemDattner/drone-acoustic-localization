% =========================================================================
% שלב 2: אנליזה וליניאריזציה — מערכת איכון אקוסטי
% פרויקט שמיים נקיים | requirements.md → FR-02, FR-07
%
% הסקריפט מבצע:
%   A) ניתוח מסנן IIR Bandpass — קטבים, אפסים, תגובת תדר, יציבות
%   B) ניתוח מרחב מצב של מסנן קלמן — יכולת צפייה (Observability)
%   C) ניתוח רגישות נקודת עבודה (Operating Point) לשינויי טמפרטורה
%
% דרישות: Signal Processing Toolbox, Control System Toolbox
% =========================================================================
clear; clc; close all;

fprintf('=== שלב 2: אנליזה וליניאריזציה ===\n\n');

%% -------------------------------------------------------------------------
%  A. ניתוח מסנן IIR Bandpass (FR-02)
% -------------------------------------------------------------------------
fprintf('--- A. ניתוח מסנן IIR ---\n');

fs   = 16000;   % תדר דגימה [Hz]
Flo  = 250;     % תדר כניסה [Hz]
Fhi  = 1200;    % תדר יציאה [Hz]
ord  = 6;       % סדר המסנן — עודכן מ-4 ל-6 (תוצאת שלב 2: -32.95dB < -40dB נדרש)

% עיצוב המסנן (זהה ל-FR-02)
bpFilt = designfilt('bandpassiir', ...
    'FilterOrder',         ord, ...
    'HalfPowerFrequency1', Flo, ...
    'HalfPowerFrequency2', Fhi, ...
    'SampleRate',          fs);

% חילוץ קטבים ואפסים דרך butter() — האלגוריתם הפנימי של designfilt
% (butter מחזיר b,a ישירות ו-roots() עובד תמיד)
Wn = [Flo, Fhi] / (fs/2);          % נורמליזציה ל-[0,1]
[b_an, a_an] = butter(ord/2, Wn, 'bandpass');
z = roots(b_an);                    % אפסים
p = roots(a_an);                    % קטבים
k = b_an(1);                        % רווח DC

% ===================== בדיקת יציבות =====================
pole_magnitudes = abs(p);
max_pole_mag    = max(pole_magnitudes);
is_stable       = all(pole_magnitudes < 1.0);

fprintf('מספר קטבים: %d\n', length(p));
fprintf('מרחק מקסימלי של קטב מהמרכז: %.6f\n', max_pole_mag);
if is_stable
    fprintf('✅ יציבות: כל הקטבים בתוך מעגל היחידה (|p| < 1)\n');
else
    fprintf('❌ אזהרה: קטב מחוץ למעגל היחידה! המסנן אינו יציב.\n');
end

% מרווח יציבות (Stability Margin)
stability_margin = 1.0 - max_pole_mag;
fprintf('מרווח יציבות (1 - |p_max|): %.6f\n\n', stability_margin);

% ===================== גרף 1: Pole-Zero Map =====================
figure('Name', 'ניתוח מסנן IIR — Pole-Zero Map', ...
       'Position', [50, 50, 700, 600], 'NumberTitle', 'off');

% ציור מעגל היחידה
theta_circ = linspace(0, 2*pi, 300);
plot(cos(theta_circ), sin(theta_circ), 'k--', 'LineWidth', 1); hold on;
plot(real(z), imag(z), 'bo', 'MarkerSize', 10, 'LineWidth', 2);
plot(real(p), imag(p), 'rx', 'MarkerSize', 12, 'LineWidth', 2.5);
plot(0, 0, 'k+', 'MarkerSize', 8, 'LineWidth', 1.5);
grid on; axis equal;
xlim([-1.3 1.3]); ylim([-1.3 1.3]);
xlabel('ציר ממשי (Real)'); ylabel('ציר מדומה (Imag)');
title(sprintf('מפת קטבים ואפסים — IIR Bandpass (250–1200 Hz, סדר %d)', ord));
legend('מעגל היחידה', 'אפסים (Zeros)', 'קטבים (Poles)', 'מרכז', ...
       'Location', 'northwest');

% הוספת הערות לקטבים
for i = 1:length(p)
    text(real(p(i))+0.02, imag(p(i))+0.04, ...
         sprintf('%.3f', abs(p(i))), 'FontSize', 7, 'Color', 'r');
end

% ===================== גרף 2: תגובת תדר (Bode / Frequency Response) =====================
figure('Name', 'ניתוח מסנן IIR — תגובת תדר', ...
       'Position', [100, 100, 900, 700], 'NumberTitle', 'off');

[H, f] = freqz(bpFilt, 2048, fs);
H_dB   = 20 * log10(abs(H));
H_phase = angle(H) * (180/pi);

% תרשים עוצמה
subplot(3,1,1);
plot(f, H_dB, 'b-', 'LineWidth', 2);
hold on;
xline(Flo,  'r--', 'LineWidth', 1.5, 'Label', sprintf('%d Hz', Flo));
xline(Fhi,  'r--', 'LineWidth', 1.5, 'Label', sprintf('%d Hz', Fhi));
xline(45,   'm:',  'LineWidth', 1.5, 'Label', '45 Hz (רעש)');
xline(550,  'g:',  'LineWidth', 1.5, 'Label', '550 Hz (רחפן)');
yline(-3,   'k--', 'LineWidth', 1, 'Label', '-3 dB');
yline(-40,  'k:',  'LineWidth', 1, 'Label', '-40 dB');
grid on; xlim([0 fs/2]); ylim([-80 5]);
xlabel('תדר (Hz)'); ylabel('עוצמה (dB)');
title('תגובת תדר — עוצמה');

% סימון דיכוי ב-45 Hz
[~, idx_45]  = min(abs(f - 45));
[~, idx_550] = min(abs(f - 550));
attenuation_45Hz  = H_dB(idx_45);
gain_550Hz        = H_dB(idx_550);
fprintf('--- B. נקודות עבודה מרכזיות ---\n');
fprintf('עוצמה ב-45 Hz:  %.2f dB (דרישה: ≤ -40 dB)\n', attenuation_45Hz);
fprintf('עוצמה ב-550 Hz: %.2f dB (נקודת עבודה נומינלית)\n', gain_550Hz);
if attenuation_45Hz <= -40
    fprintf('✅ FR-02: דיכוי רעש 45 Hz עומד בדרישה\n\n');
else
    fprintf('❌ FR-02: דיכוי רעש 45 Hz אינו עומד בדרישה! נדרש עדכון.\n\n');
end

% תרשים פאזה
subplot(3,1,2);
plot(f, H_phase, 'm-', 'LineWidth', 1.5);
hold on;
xline(Flo, 'r--', 'LineWidth', 1.5);
xline(Fhi, 'r--', 'LineWidth', 1.5);
grid on; xlim([0 fs/2]);
xlabel('תדר (Hz)'); ylabel('פאזה (°)');
title('תגובת תדר — פאזה');

% עיכוב קבוצתי (Group Delay)
subplot(3,1,3);
[gd, f_gd] = grpdelay(bpFilt, 2048, fs);
plot(f_gd, gd / fs * 1000, 'g-', 'LineWidth', 1.5);
hold on;
xline(Flo, 'r--', 'LineWidth', 1.5);
xline(Fhi, 'r--', 'LineWidth', 1.5);
grid on; xlim([0 fs/2]); ylim([0 inf]);
xlabel('תדר (Hz)'); ylabel('עיכוב קבוצתי (ms)');
title('עיכוב קבוצתי (Group Delay)');

% דיווח עיכוב בנקודת עבודה
[~, idx_550_gd] = min(abs(f_gd - 550));
delay_550_ms = gd(idx_550_gd) / fs * 1000;
fprintf('עיכוב קבוצתי ב-550 Hz: %.2f ms\n', delay_550_ms);
fprintf('(כלול בחישוב לטנסי כולל — PR-02b: ≤ 100 ms)\n\n');

%% -------------------------------------------------------------------------
%  B. ניתוח מרחב מצב — Kalman Filter (FR-07)
% -------------------------------------------------------------------------
fprintf('--- C. ניתוח Kalman — יכולת צפייה (Observability) ---\n');

Ts = 1/20;  % קצב עדכון קלמן (20 Hz)

% מטריצת מעבר מצב A (קינמטיקה ליניארית — תנועה אחידה)
A = [1 Ts 0  0  0  0;
     0  1 0  0  0  0;
     0  0 1 Ts  0  0;
     0  0 0  1  0  0;
     0  0 0  0  1 Ts;
     0  0 0  0  0  1];

% מטריצת מדידה C (מודדים θ, α, R)
C = [1 0 0 0 0 0;
     0 0 1 0 0 0;
     0 0 0 0 1 0];

% מטריצת רעש תהליך Q
Q = diag([0.01, 0.1, 0.01, 0.1, 0.5, 1.0]);

% מטריצת רעש מדידה R (מבוסס PR-01)
R_meas = diag([(deg2rad(2))^2, (deg2rad(2))^2, 1.0^2]);

% בדיקת יכולת צפייה (Observability)
Obs_matrix = obsv(A, C);
rank_obs   = rank(Obs_matrix);
n_states   = size(A, 1);

fprintf('דרגת מטריצת ה-Observability: %d / %d\n', rank_obs, n_states);
if rank_obs == n_states
    fprintf('✅ המערכת ניתנת לצפייה מלאה (Fully Observable)\n');
else
    fprintf('❌ המערכת אינה ניתנת לצפייה מלאה! יש לבדוק את מטריצת C.\n');
end

% ===================== ערכים עצמיים של A =====================
eigenvalues_A = eig(A);
fprintf('\nערכים עצמיים של A (מטריצת מעבר מצב):\n');
for i = 1:length(eigenvalues_A)
    fprintf('  λ_%d = %.4f (|λ| = %.4f)\n', i, eigenvalues_A(i), abs(eigenvalues_A(i)));
end

all_stable_A = all(abs(eigenvalues_A) <= 1.0);
if all_stable_A
    fprintf('✅ מודל המצב יציב (כל |λ| ≤ 1)\n');
end

% ===================== פתרון Riccati לרווח Kalman בשיווי-משקל =====================
fprintf('\n--- D. חישוב רווח קלמן (Steady-State Kalman Gain) ---\n');

% פתרון משוואת Discrete Algebraic Riccati
try
    [P_ss, ~, K_ss] = idare(A', C', Q, R_meas);
    K_kalman = K_ss';
    fprintf('רווח קלמן בשיווי-משקל (K):\n');
    disp(K_kalman);
    fprintf('✅ משוואת Riccati נפתרה בהצלחה\n');
catch ME
    fprintf('⚠️  לא ניתן לפתור Riccati: %s\n', ME.message);
    fprintf('   ייתכן שנדרש כוונון של Q ו-R\n');
end

%% -------------------------------------------------------------------------
%  C. ניתוח רגישות לשינוי מהירות הקול (טמפרטורה)
% -------------------------------------------------------------------------
fprintf('\n--- E. ניתוח רגישות — שינויי טמפרטורה ---\n');

T_celsius = -10:5:40;       % טמפרטורות בדיקה (°C)
c_vals    = 331.3 + 0.606 * T_celsius;  % מהירות קול כפונקציה של טמפרטורה
d_nominal = 343 / (2 * 1200);           % מרחק נומינלי

theta_true_test = 45;   % [°]
alpha_true_test = 60;   % [°]
f_test          = 550;  % [Hz]

theta_rad = deg2rad(theta_true_test);
alpha_rad = deg2rad(alpha_true_test);

theta_errors = zeros(size(T_celsius));
alpha_errors = zeros(size(T_celsius));

for i = 1:length(T_celsius)
    c_i = c_vals(i);
    % TDoA = tau_minus - tau_plus (סימן חיובי לכיוון +x)
    tau_x_plus  = -(d_nominal/2) * cos(alpha_rad) * cos(theta_rad) / c_i;
    tau_x_minus =  (d_nominal/2) * cos(alpha_rad) * cos(theta_rad) / c_i;
    tau_y_plus  = -(d_nominal/2) * cos(alpha_rad) * sin(theta_rad) / c_i;
    tau_y_minus =  (d_nominal/2) * cos(alpha_rad) * sin(theta_rad) / c_i;

    delta_psi_x = 2 * pi * f_test * (tau_x_minus - tau_x_plus);
    delta_psi_y = 2 * pi * f_test * (tau_y_minus - tau_y_plus);
    delta_psi_x = atan2(sin(delta_psi_x), cos(delta_psi_x));
    delta_psi_y = atan2(sin(delta_psi_y), cos(delta_psi_y));

    dt_x_est = delta_psi_x / (2 * pi * f_test);
    dt_y_est = delta_psi_y / (2 * pi * f_test);

    theta_est = rad2deg(atan2(dt_y_est, dt_x_est));
    arg = (343 * sqrt(dt_x_est^2 + dt_y_est^2)) / d_nominal;
    arg = max(-1, min(1, arg));
    alpha_est = rad2deg(acos(arg));

    theta_errors(i) = abs(theta_est - theta_true_test);
    alpha_errors(i) = abs(alpha_est - alpha_true_test);
end

figure('Name', 'ניתוח רגישות — טמפרטורה', ...
       'Position', [200, 200, 800, 400], 'NumberTitle', 'off');

subplot(1,2,1);
plot(T_celsius, theta_errors, 'b-o', 'LineWidth', 2);
hold on;
yline(2, 'r--', 'LineWidth', 1.5, 'Label', 'גבול PR-01 (2°)');
grid on;
xlabel('טמפרטורה (°C)'); ylabel('שגיאת אזימוט (°)');
title('שגיאת אזימוט vs. טמפרטורה');

subplot(1,2,2);
plot(T_celsius, alpha_errors, 'm-o', 'LineWidth', 2);
hold on;
yline(2, 'r--', 'LineWidth', 1.5, 'Label', 'גבול PR-01 (2°)');
grid on;
xlabel('טמפרטורה (°C)'); ylabel('שגיאת הגבהה (°)');
title('שגיאת הגבהה vs. טמפרטורה');

sgtitle('ניתוח רגישות: השפעת שינויי טמפרטורה על דיוק האיכון');

max_theta_err = max(theta_errors);
max_alpha_err = max(alpha_errors);
fprintf('שגיאת אזימוט מקסימלית (טמפ. -10°C עד 40°C): %.3f°\n', max_theta_err);
fprintf('שגיאת הגבהה מקסימלית (טמפ. -10°C עד 40°C): %.3f°\n', max_alpha_err);

if max_theta_err < 2.0 && max_alpha_err < 2.0
    fprintf('✅ PR-01: המערכת עומדת בדרישות הדיוק על פני כל טווח הטמפרטורות\n');
else
    fprintf('⚠️  PR-01: נדרש תיקון טמפרטורה אדפטיבי (c = 331.3 + 0.606·T)\n');
    fprintf('   הצעה: הוסף מדחום בכניסה ועדכן c בזמן אמת\n');
end

%% -------------------------------------------------------------------------
%  סיכום ניתוח
% -------------------------------------------------------------------------
fprintf('\n=== סיכום שלב 2 ===\n');
fprintf('%-45s %s\n', 'בדיקה', 'תוצאה');
fprintf('%s\n', repmat('-', 1, 55));
fprintf('%-45s %s\n', 'יציבות מסנן IIR', ternary_str(is_stable,    '✅ יציב', '❌ לא יציב'));
fprintf('%-45s %s\n', 'דיכוי רעש 45 Hz ≥ 40 dB',  ternary_str(attenuation_45Hz <= -40, '✅ עובר', '❌ נכשל'));
fprintf('%-45s %s\n', 'Kalman — Observability מלא', ternary_str(rank_obs == n_states, '✅ עובר', '❌ נכשל'));
fprintf('%-45s %s\n', 'יציבות מודל מצב A',          ternary_str(all_stable_A, '✅ יציב', '❌ לא יציב'));
fprintf('%-45s %s\n', 'עמידה בדרישות דיוק - טמפרטורה', ...
    ternary_str(max_theta_err < 2.0 && max_alpha_err < 2.0, '✅ עובר', '⚠️  נדרש תיקון'));

fprintf('\n--- הנחיות להמשך ---\n');
fprintf('1. אשר את תצוגת 4 הגרפים שנפתחו.\n');
fprintf('2. וודא שכל ✅ מופיעים בסיכום לעיל לפני המשך לשלב 3.\n');
fprintf('3. שמור את הגרפים (File > Save As) לתיקיית הפרויקט.\n');

% =========================================================================
% פונקציית עזר
% =========================================================================
function s = ternary_str(cond, a, b)
    if cond; s = a; else; s = b; end
end
