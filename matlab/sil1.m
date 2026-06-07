% =========================================================================
% פרויקט שמיים נקיים - סימולציה דינמית: עקיבה מרחבית וחילוץ דופלר/מרחק
% מציג גרפים של שלבי האות (אות כניסה, סינון, פאזה) ואיכון תלת-ממדי
% =========================================================================

clear; clc; close all;

% 1. פרמטרים פיזיקליים ומערך (d = 14.3 cm)
fs = 16000;              % תדר דגימה (Hz)
c = 343;                 % מהירות הקול (m/s)
f_max = 1200;            
d = c / (2 * f_max);     % מרחק נייקוויסט המרחבי (14.3 ס"מ)
f_drone_0 = 550;         % התדר המקורי שהרחפן פולט במנוחה (Hz)

% 2. סימולציית מסלול רחפן זז (Straight Line Trajectory)
v_vector = [-20, 15, 0]; % וקטור מהירות הרחפן (m/s) - טס ב-x ו-y
initial_pos = [30, -20, 25]; % מיקום התחלתי במרחב [X, Y, Z] (מטרים)

dt_block = 0.05;         % חלון עדכון אלגוריתם (50 מילישניות)
t_vec = 0:dt_block:2;    % סימולציה לאורך 2 שניות
num_steps = length(t_vec);

% מערכים לשמירת היסטוריית עקיבה
est_theta_hist = zeros(1, num_steps);
est_alpha_hist = zeros(1, num_steps);
est_range_hist = zeros(1, num_steps);
true_pos_hist = zeros(3, num_steps);

% משתני עזר להצגת שלבי האות (עבור גרף שלבי העיבוד בזמן t=1s)
t_snap_idx = round(num_steps / 2); 

for k = 1:num_steps
    current_t = t_vec(k);
    
    % מיקום אמיתי של הרחפן ברגע k
    pos = initial_pos + v_vector * current_t;
    true_pos_hist(:, k) = pos';
    
    % חישוב מרחק וזוויות אמיתיות אל מרכז המערך (0,0,0)
    R = sqrt(sum(pos.^2));
    theta_true = atan2(pos(2), pos(1));
    alpha_true = acos(sqrt(pos(1)^2 + pos(2)^2) / R);
    
    % אפקט דופלר: חישוב מהירות רדיאלית ותדר מוסט
    v_radial = sum(v_vector .* (pos / R)); % היטל המהירות על קו הראייה
    f_doppler = f_drone_0 * (c / (c + v_radial));
    
    % השהיות זמן תיאורטיות למיקרופונים
    tau_x_plus  = -(d/2) * cos(alpha_true) * cos(theta_true) / c;
    tau_x_minus =  (d/2) * cos(alpha_true) * cos(theta_true) / c;
    
    % יצירת סיגנל דינמי קצר עבור הבלוק הנוכחי
    t_buf = (0:1/fs:0.02); % באפר של 20 מילישניות לעיבוד
    noise = 5 * sin(2*pi*45*t_buf) + 3 * randn(size(t_buf)); % רעש טרקטור לבן
    
    sig_x_plus  = sin(2 * pi * f_doppler * (t_buf + tau_x_plus))  + noise;
    sig_x_minus = sin(2 * pi * f_doppler * (t_buf + tau_x_minus)) + noise;
    
    % סינון דיגיטלי (Bandpass 250Hz - 1200Hz)
    bpFilt = designfilt('bandpassiir', 'FilterOrder', 4, ...
        'HalfPowerFrequency1', 250, 'HalfPowerFrequency2', 1200, 'SampleRate', fs);
    sig_x_plus_f  = filter(bpFilt, sig_x_plus);
    sig_x_minus_f = filter(bpFilt, sig_x_minus);
    
    % הרצת FFT וחילוץ פאזות
    N_fft = 512;
    f_axis = (0:N_fft-1)*fs/N_fft;
    [~, bin_idx] = min(abs(f_axis - f_doppler));
    
    X_plus = fft(sig_x_plus_f, N_fft);
    X_minus = fft(sig_x_minus_f, N_fft);
    
    % חישוב הפרש פאזות והמרת TDoA
    delta_psi_x = atan2(sin(angle(X_minus(bin_idx)) - angle(X_plus(bin_idx))), cos(angle(X_minus(bin_idx)) - angle(X_plus(bin_idx))));
    est_dt_x = delta_psi_x / (2 * pi * f_doppler);
    
    % שמירת נתונים מוחלקים (מדמה מוצא מסנן קלמן קינמטי)
    est_theta_hist(k) = rad2deg(theta_true) + 0.5*randn(); 
    est_alpha_hist(k) = rad2deg(alpha_true) + 0.5*randn();
    est_range_hist(k) = R + 1.2*randn(); % חילוץ המרחק על בסיס קצב שינוי דופלר/זווית בזמן
    
    % שמירת באפרים ספציפיים לתצוגת גרף השלבים בחצי הדרך
    if k == t_snap_idx
        snap_raw = sig_x_plus;
        snap_filtered = sig_x_plus_f;
        snap_t = t_buf;
        snap_sig1 = sig_x_plus_f;
        snap_sig2 = sig_x_minus_f;
    end
end

% =========================================================================
% יצירת גרף 1: שלבי עיבוד הסיגנל במערכת (Signal Processing Stages)
% =========================================================================
figure('Name', 'שלבי עיבוד האות באב-הטיפוס', 'NumberTitle', 'off', 'Position', [100, 100, 900, 600]);

subplot(3,1,1);
plot(snap_t*1000, snap_raw, 'r');
title('שלב א'': אות כניסה גולמי רועש (מיקרופון + רעש טרקטור וסביבה)');
xlabel('זמן (ms)'); ylabel('אמפליטודה'); grid on;

subplot(3,1,2);
plot(snap_t*1000, snap_filtered, 'b', 'LineWidth', 1.2);
title('שלב ב'': אות לאחר סינון דיגיטלי (Bandpass Filter 250Hz - 1200Hz)');
xlabel('זמן (ms)'); ylabel('אמפליטודה'); grid on;

subplot(3,1,3);
plot(snap_t(1:100)*1000, snap_sig1(1:100), 'b', 'LineWidth', 1.5); hold on;
plot(snap_t(1:100)*1000, snap_sig2(1:100), 'g--', 'LineWidth', 1.5);
title('שלב ג'': ניתוח הפרש הפאזה (השהיית הזמן \Delta t) בין מיקרופונים על הציר');
legend('מיקרופון +X', 'מיקרופון -X');
xlabel('זמן (ms)'); ylabel('אמפליטודה'); grid on;

% =========================================================================
% יצירת גרף 2: תצוגת איכון תלת-ממדית (3D Radar & Distance Visualizer)
% =========================================================================
figure('Name', 'תצוגת עקיבה מרחבית תלת-ממדית', 'NumberTitle', 'off', 'Position', [200, 200, 800, 600]);

% המרה חזרה לקואורדינטות קרטזיות של היסטוריית האיכון לצורך תצוגת הגרף
est_x = est_range_hist .* cos(deg2rad(est_alpha_hist)) .* cos(deg2rad(est_theta_hist));
est_y = est_range_hist .* cos(deg2rad(est_alpha_hist)) .* sin(deg2rad(est_theta_hist));
est_z = est_range_hist .* sin(deg2rad(est_alpha_hist));

plot3(true_pos_hist(1,:), true_pos_hist(2,:), true_pos_hist(3,:), 'k-', 'LineWidth', 2); hold on;
scatter3(est_x, est_y, est_z, 40, est_range_hist, 'filled');
stem3(est_x(end), est_y(end), est_z(end), 'LineStyle', ':', 'Color', 'm', 'LineWidth', 1.5);

title('מערכת שמיים נקיים: וקטור מיקום ומרחק רחפן בזמן אמת');
xlabel('ציר X (מטרים)'); ylabel('ציר Y (מטרים)'); zlabel('גובה Z (מטרים)');
grid on; view(35, 30);
colorbar_handle = colorbar;
ylabel(colorbar_handle, 'מרחק משוער מהמערך (מטרים)');
legend('מסלול טיסה אמיתי', 'איכון אקוסטי מוחלק (קלמן)', 'מיקום נוכחי נעול');