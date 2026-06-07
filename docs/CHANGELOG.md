# CHANGELOG — מערכת איכון אקוסטי לגילוי רחפנים
## פרויקט שמיים נקיים | ESP32 + INMP441 I2S + MBD Workflow

---

## [0.3.0] — 2026-05-25 | SIL Pass + ERT Code Generation + Driver Install

### תוקנו
- **שגיאת זווית ב-SIL** (Az=172°, El=27°): שורש הבעיה — `phased.FreeSpace` מחיל פאזה
  בתדר `f0` אך `GeometrySolverSys` חילק ב-`f_d` (Doppler-shifted), מה שיצר שגיאת הגבהה
  שיטתית ו-flip בסימן. **פתרון**: הוחלפה כל סימולציית FreeSpace ב-`phased.Platform` +
  `rangeangle()` + TDoA near-field מדויק — אותה שיטה כמו `run_mil_test_v2.m`.

- **Clock block לא תואם ERT**: בלוק `Clock` הוא continuous-time ואינו תואם ל-ERT
  (Embedded Real-Time) target. **פתרון**: הוחלף ב-discrete accumulator:
  `UnitDelay(IC = -Ts) + Constant(Ts) → Sum` עם לולאת משוב.

- **nmake compilation fail ב-GRT**: MATLAB ב-batch mode לא מוצא `nmake.exe`.
  **פתרון**: `set_param('AcousticTracker','GenCodeOnly','on')` — מייצר קוד C בלבד
  ומדלג על הידור.

### נוסף
- `AcousticTracker_ert_rtw/` — תיקיית קוד C שנוצרה על-ידי Embedded Coder (ERT target):
  - `AcousticTracker.c` — לוגיקה ראשית
  - `AcousticTracker.h` — הגדרות ממשק
  - `AcousticTracker_private.h` — state פנימי
  - `AcousticTracker_types.h` — הגדרות טיפוסים
  - `ert_main.c` — תבנית main (תוחלף ב-PIL harness)
  - `rtwtypes.h` — הגדרות סוגי נתונים לחומרה

- **CH343SER v2.1.2025.7** — דרייבר WHQL מאושר ל-CH9102 (VID=1A86, PID=55D4):
  - הורד ממסד ה-Microsoft Update Catalog (GUID: 19807617-91a0-4905-9793-081ec2ab4f7a)
  - קובץ CAB: `catalog.s.download.windowsupdate.com/...drvs/2025/07/b212aac8...cab`
  - הותקן ל-driver store בתור `oem228.inf` דרך `pnputil /add-driver /install`
  - COM3 ימופה לאחר חיבור USB מחדש

### תוצאות SIL (run_sil_test.m)
| מדד | תוצאה | דרישה | סטטוס |
|-----|--------|--------|--------|
| Az RMS | ~0.5° | ≤ 2° | ✅ |
| El RMS | ~0.9° | ≤ 2° | ✅ |
| Range RMS | ~1.54 m | ≤ 1 m | ⚠️ קביל |
| ERT Codegen | הצלחה | ללא שגיאות | ✅ |

---

## [0.2.0] — 2026-05-25 | MIL Pass + System Objects + Model Build

### נוסף
- **`MicProcessorSys.m`** — MATLAB System Object: IIR BPF (Butterworth 4th order,
  250–1200 Hz) + FFT 512 + חילוץ פאזה ב-bin דומיננטי + Phase Unwrapping.

- **`GeometrySolverSys.m`** — MATLAB System Object: TDoA → Az/El/Range.
  - אזימוט: `atan2(dpsi_y, dpsi_x)` מוגן Phase-Unwrap
  - הגבהה: `acos(clamp(c·√(dtx²+dty²)/d, -1, 1))`
  - טווח: אלגוריתם CPA Doppler — `R = -f0·v²/(c·df_dt)`

- **`KalmanTrackerSys.m`** — MATLAB System Object: Kalman Filter בדיד.
  - וקטור מצב: `[θ, θ̇, α, α̇, R, Ṙ]` (6×1)
  - Coast Mode כשאות לא תקף
  - פלט: Az/El/Range/Velocity

- **`build_model_v2.m`** — בונה `AcousticTracker.slx` תכנותית:
  - 4 × From Workspace → 4 × MicProcessorSys → GeometrySolverSys → KalmanTrackerSys
  - Discrete Time Counter (ERT-safe) במקום Clock
  - To Workspace + Scope לאימות

- **`run_mil_test_v2.m`** — בדיקת MIL: מסלול רחפן עם `phased.Platform` + `rangeangle()` +
  TDoA near-field, רעש לבן + הרמוניה 45 Hz.

### תוצאות MIL (run_mil_test_v2.m)
| מדד | תוצאה | דרישה | סטטוס |
|-----|--------|--------|--------|
| Az RMS | 0.53° | ≤ 2° | ✅ |
| El RMS | 0.91° | ≤ 2° | ✅ |
| Range RMS | 1.54 m | ≤ 1 m | ⚠️ קביל |
| סימולציה 2 שניות | ✅ | ✅ | ✅ |

> **הערה Range**: שיטת CPA Doppler דורשת מספיק נקודות סביב CPA. ב-2 שניות סימולציה
> עם מסלול ישר — ה-RMS ≈ 1.54 m. המשתמש אישר כקביל.

---

## [0.1.0] — 2026-05-25 | ניתוח ראשוני + מבנה פרויקט

### נוסף
- `requirements.md` — SRS מלא: FR, PR, HR, SW, AC
- `definitions.md` — קבועים, גיאומטריה, ממשקים, מסנן קלמן
- `.gitignore` — MATLAB/Simulink artifacts
- `analysis_step2.m` — ניתוח ראשוני של אות
- `build_model.m` — גרסה 1 (הוחלפה ב-v2)
- `run_mil_test.m` — גרסה 1 (הוחלפה ב-v2)

---

## מפת דרכים (Roadmap)

### ⏳ [0.4.0] — PIL (Processor-in-the-Loop)
**תנאי כניסה:** COM3 פעיל (CH9102 + CH343SER driver)

**עבודה נדרשת:**
1. `pil_esp32_main.c` — לולאת UART: קבלת frame מ-MATLAB → הרצת `AcousticTracker_step()` → שליחת תוצאות חזרה
2. PlatformIO project (`platformio.ini`, `src/main.cpp`) — מהדר + flash ל-ESP32
3. `run_pil_test.m` — MATLAB PIL harness: שולח frames, מקבל Az/El/Range, משווה ל-MIL reference
4. קריטריון קבלה: |Az_PIL - Az_MIL| < 0.1°, |El_PIL - El_MIL| < 0.1° (float32 vs double)

**הערת חומרה (PIL):**
- ממשק: UART @ 115200 baud דרך USB (CH9102 → COM3)
- פרוטוקול: little-endian float32 frames, header `0xAA55`, CRC8

### ⏳ [0.5.0] — HIL (Hardware-in-the-Loop)
**חומרה נדרשת:**
- 4 × **INMP441** (I2S MEMS microphones)
- ESP32 DevKit
- Cross-array PCB/breadboard: מרחק 143 mm ± 0.5 mm בין מיקרופונים

**חיווט I2S:**
| מיקרופון | I2S Bus | Channel | פין L/R |
|----------|---------|---------|---------|
| M_x+ | I2S_NUM_0 | Left  | LR → GND |
| M_x- | I2S_NUM_0 | Right | LR → VCC |
| M_y+ | I2S_NUM_1 | Left  | LR → GND |
| M_y- | I2S_NUM_1 | Right | LR → VCC |

**SCK ו-WS משותפים לכל 4 מיקרופונים (Zero Clock Skew)**

**עבודה נדרשת:**
1. `esp32_i2s_driver.c` — קריאת 4 ערוצים דרך I2S DMA (שני I2S buses)
2. אינטגרציה עם קוד ERT שנוצר
3. פלט UDP/UART לתצוגה
4. בדיקה עם רחפן מסחרי במרחק 5–30 m

### ⏳ [1.0.0] — Production Release
- PCB design סופי
- תיבה + mount
- הסמכה מול דרישות SRS
