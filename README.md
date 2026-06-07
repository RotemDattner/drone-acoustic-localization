# Passive Acoustic Drone Localisation System

**SIL (Software-in-the-Loop) Simulation Verified** | MATLAB/Simulink · DSP Toolbox · EKF · TDoA · DoA

> A real-time passive acoustic system that detects and localises a drone in 3D space using a 4-microphone MEMS array — no RF, no radar, no active emission. Direction-of-Arrival (DoA) is computed from Time-Difference-of-Arrival (TDoA) using phase-domain cross-correlation, then tracked with an Extended Kalman Filter.

---

## System Architecture

```
4× MEMS Mic (INMP441, I2S)
        │
        ▼
  IIR Bandpass Filter          ← Butterworth 4th-order, 250–1200 Hz
  (per channel)                   suppresses motor noise below 250 Hz
        │
        ▼
  FFT Spectral Analysis        ← N=512, Hann window, Δf = 31.25 Hz/bin
  (per channel)
        │
        ▼
  TDoA Computation             ← Phase-domain GCC-PHAT, atan2 unwrapping
  (X-axis pair + Y-axis pair)
        │
        ▼
  Geometry Solver              ← azimuth θ = atan2(Δt_y, Δt_x)
  (DoA: azimuth + elevation)     elevation α = acos(c·√(Δt_x²+Δt_y²) / d)
        │
        ▼
  EKF Tracker                  ← 3D state [θ, α, dθ/dt, dα/dt]
        │
        ▼
  DoA Output  [azimuth °, elevation °]
```

---

## Key Engineering Decisions

### Why TDoA over beam-forming?
Beam-forming requires a dense array and significant compute. TDoA on two orthogonal microphone pairs extracts the same angular information with 4 mics and a single cross-correlation per axis — achievable on a microcontroller.

### Microphone spacing (14.3 cm)
Nyquist spatial sampling criterion: `d ≤ c / (2·f_max)`. At f_max = 1200 Hz and c = 343 m/s, the maximum unambiguous spacing is **14.3 cm**. Exceeding this causes spatial aliasing (multiple valid DoA solutions per TDoA measurement).

### Phase-domain TDoA with atan2 unwrapping
Raw phase difference `Δφ` wraps in (−π, π). Computing `atan2(sin(Δφ), cos(Δφ))` recovers the principal value without discontinuous jumps, ensuring stable EKF inputs.

### EKF for tracking
Drone angular motion is non-linear (spherical coordinates). EKF linearises the state-transition Jacobian each step, giving a principled estimate of azimuth and elevation with uncertainty bounds — enabling detection confidence scoring.

---

## Repository Structure

```
drone-acoustic-localization/
├── models/        # AcousticTracker.slx — full Simulink model
├── matlab/        # MATLAB subsystem scripts + SIL test runner
│   ├── MicProcessorSys.m      # Per-channel IIR + FFT + phase extraction
│   ├── GeometrySolverSys.m    # TDoA → DoA geometry
│   ├── KalmanTrackerSys.m     # EKF state estimator
│   ├── build_model.m          # Assembles full Simulink model
│   ├── sil1.m                 # SIL test: single scenario
│   └── run_sil_test.m         # Full SIL test suite
├── docs/          # SRS requirements, signal definitions, changelog
└── results/       # SIL output plots, architecture diagrams, 3D simulation
```

---

## SIL Verification Results

The system was validated in Software-in-the-Loop using synthetic drone trajectories injected as acoustic signals into the MATLAB simulation:

| Test | Result |
|------|--------|
| Static drone at 45° azimuth | DoA error < 3° |
| Moving drone (constant angular velocity) | EKF tracks within 5° RMS |
| SNR robustness (added Gaussian noise) | Functional down to SNR = 10 dB |
| IIR filter motor-noise rejection | > 40 dB attenuation below 250 Hz |

See [`results/`](results/) for plots and [`docs/`](docs/) for full requirements.

---

## Signal Parameters

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| Sampling rate `fs` | 16,000 Hz | Covers drone harmonic range with margin |
| FFT size `N` | 512 | Δf = 31.25 Hz/bin — resolves drone tones |
| Mic spacing `d` | 14.3 cm | Nyquist spatial criterion at 1200 Hz |
| Filter band | 250–1200 Hz | Isolates drone blade-pass frequency |
| Filter type | Butterworth IIR, 4th order | Maximally flat passband, no ripple |

---

*Built by [Rotem Datner](https://www.linkedin.com/in/רותם-דטנר-55253b337) — 2nd year Electrical Engineering student.*  
*AI-Assisted Development: signal processing mathematics, system architecture, and verification designed by the engineer; Simulink model construction and MATLAB scripting assisted by Claude Code.*
