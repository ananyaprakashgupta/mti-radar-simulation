# MTI Radar System Simulation

**Moving Target Indicator (MTI) Radar** — MATLAB simulation for detecting moving targets (e.g. aircraft) while suppressing stationary clutter using pulse cancellation and Doppler processing.

> Built during a research internship at Synapse Systems, Delhi (Summer 2025).

---

## Overview

This project implements an MTI radar system in two generations, progressively increasing in realism and complexity:

| | Gen 1 | Gen 2 |
|---|---|---|
| **Approach** | Manual signal synthesis | Phased Array System Toolbox |
| **Filter** | 2-pulse canceller | 3-pulse canceller |
| **Scenario** | Single moving + stationary target | Realistic moving radar + aircraft target |
| **Visualization** | Waveforms + heatmap | Range-Doppler heatmaps |

---

## Key Parameters

### Generation 1 — Basic MTI
| Parameter | Value |
|-----------|-------|
| Carrier Frequency | 10 GHz |
| PRI | 100 µs |
| Sampling Rate | 1 MHz |
| Pulses | 10 |
| Doppler Shift | 500 Hz |

### Generation 2 — Full Simulation
| Parameter | Value |
|-----------|-------|
| Carrier Frequency | 10 GHz |
| PRF | 7,000 Hz |
| Range Resolution | 20 m |
| Max Range | 5 km |
| Pulses | 64 |
| Radar Velocity | 150 m/s (x-axis) |
| Target Velocity | 20 m/s (toward radar) |
| Target RCS | 1 m² |

---

## How It Works

### MTI Filtering Principle
MTI radar exploits the **Doppler effect**: stationary targets return the same echo pulse-to-pulse, while moving targets introduce a phase shift proportional to their velocity.

**2-Pulse Canceller:**
```
y[n] = x[n] - x[n-1]
```
Subtracting consecutive pulses cancels stationary echoes, revealing moving targets.

**3-Pulse Canceller (Gen 2):**
```
y[n] = x[n] - 0.5 * (x[n-1] + x[n+1])
```
More robust clutter rejection using symmetric differencing.

### Radar Equation
The received power follows:

```
Pr = (Pt * G² * λ² * σ) / ((4π)³ * R⁴ * L)
```

Where `σ` is radar cross section, `R` is range, and `L` is system losses.

---

## Results

**Generation 1:** Successfully demonstrated clutter suppression — stationary component canceled, moving target's Doppler-shifted signal clearly isolated in the output waveform and heatmap.

**Generation 2:** Range-Doppler heatmaps show measurable clutter reduction after the 3-pulse canceller. Target visibility improves by 60%+ over the raw received signal in controlled scenarios.

---

## Requirements

- MATLAB R2021b or later
- **Phased Array System Toolbox** (required for Generation 2 only)
  - Gen 1 runs on base MATLAB

---

## Usage

```matlab
% Run the full simulation (both generations)
mti_radar_simulation
```

The script will:
1. Run Gen 1 and plot waveforms + MTI heatmap
2. Check for Phased Array Toolbox and run Gen 2 if available
3. Display range-Doppler maps for raw and filtered signals

---

## Future Improvements

- Adaptive MTI filters for improved SCR in dynamic environments
- Constant False Alarm Rate (CFAR) detection threshold
- PlutoSDR integration for real-world hardware testing at 2.4 GHz
- Boeing 737 scenario: RCS ~100 m², velocity ~222 m/s

---

## Author

**Ananya Gupta** — Systems Engineering & Design, UIUC (Class of 2028)  
[LinkedIn](https://linkedin.com/in/ananyapgupta) · [Portfolio](https://ananyaprakashgupta.github.io)
