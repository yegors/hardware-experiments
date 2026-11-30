# Beam Steering + Scanning Proposal (CN0566 Phaser)

## Goal
Improve effective detection quality and usable azimuth coverage by actively steering/scanning the phased-array beam, then fusing multi-look detections into stable tracks on the Radar Screen.

## Why this is needed
Current monopulse angle estimation is strongest near boresight and degrades toward larger azimuth. A fixed beam can miss or weakly observe off-boresight targets.

Beam steering/scanning addresses this by:
- Increasing SNR for off-axis targets by pointing gain at them.
- Expanding practical angular coverage beyond fixed-boresight reliability.
- Reducing phantom detections through multi-look confirmation.

## Scope (MVP first)
1. Keep existing FMCW + CFAR + tracker pipeline intact.
2. Add a scan scheduler that steps beam azimuth over a limited sector.
3. Tag each frame with commanded beam angle.
4. Compensate measured target angle into a global/body frame.
5. Feed compensated detections to tracker and Radar Screen.

No hardware redesign required for MVP.

## Proposed Architecture

### 1) Scan Scheduler
Add a scheduler module (new file suggested: `Playground/lib/scan_scheduler.py`) that outputs per-frame beam command:
- **Modes**:
  - `fixed`: current behavior
  - `sector_sweep`: e.g. `[-30, +30]` in discrete steps
  - `adaptive_track`: dwell near active tracks, occasional sweep refresh
- **Parameters**:
  - `scan_min_deg`, `scan_max_deg`
  - `scan_step_deg`
  - `dwell_frames`
  - `refresh_period_frames`

### 2) Hardware Beam Command Path
Use ADAR1000 phase control to set beam direction at frame boundaries:
- Apply beam command once per CPI/frame before capture.
- Record actual applied beam angle in frame metadata.
- Enforce guardrails (max step rate, min settle time, command bounds).

### 3) Detection Frame Compensation
For each detection with local monopulse angle `theta_local` and beam steering angle `theta_beam`:

- Global/body angle approximation:
  - `theta_global = theta_beam + theta_local`
- Then project to map:
  - `x = r * sin(theta_global)`
  - `y = r * cos(theta_global)`

For larger steering angles, include a calibration lookup table (LUT) for bias correction:
- `theta_global = theta_beam + f_cal(theta_local, theta_beam)`

### 4) Multi-Look Confirmation Layer
Before tracker update, add optional confirmation logic across nearby scans:
- A candidate must appear in at least `K` of `N` looks within gated `(range, velocity, angle)` distance.
- This suppresses one-frame ghosts and sidelobe artifacts.

Suggested defaults:
- `N=3`, `K=2`
- range gate: 1.0 m
- velocity gate: 0.8 m/s
- angle gate: 5 deg

### 5) Tracker Integration
Keep existing Kalman tracker but feed compensated global angles:
- State remains `[range, velocity, azimuth]`.
- Increase angle process noise modestly during fast scan stepping.
- Keep M-of-N confirmation for tracks.

## UX / GUI Plan
Add scan controls to the existing parameter tree in `Playground/lib/gui.py`:
- `scan_mode` (`fixed`, `sector_sweep`, `adaptive_track`)
- `scan_sector_deg` (e.g. 30)
- `scan_step_deg` (e.g. 5)
- `scan_dwell` (frames)
- `scan_refresh` (frames)
- `scan_enabled` toggle

Radar Screen overlays:
- Current beam direction line.
- Optional sector boundaries.
- Optional per-detection marker tint by beam index/look age.

## Calibration Requirements
1. **Beam command to true angle mapping**:
   - Build LUT from commanded angle -> measured boresight using a known reflector.
2. **Monopulse bias vs steering angle**:
   - Estimate `f_cal(theta_local, theta_beam)` to reduce angle bias.
3. **Confidence model update**:
   - Reduce confidence for edge-of-sector and low-SNR conditions.

## Performance / Timing Budget
- Beam update must not violate frame cadence.
- Keep scheduler + compensation overhead under ~5% CPU.
- Keep tracker update complexity unchanged (still sparse target count).

## Risks and Mitigations
- **Risk**: Beam command latency causes angle mismatch.
  - **Mitigation**: Timestamp and log applied command per frame; compensate with one-frame delay if needed.
- **Risk**: Wide-step scanning reduces revisit rate per direction.
  - **Mitigation**: Adaptive dwell near active tracks + periodic sector refresh.
- **Risk**: More looks create duplicate detections.
  - **Mitigation**: Multi-look fusion and stricter pre-tracker gating.

## Implementation Phases

### Phase A — Sector Sweep Foundation (lowest risk)
- Add scheduler (`fixed` + `sector_sweep`).
- Apply beam command per frame.
- Compensate angles and display beam line.
- Log `beam_deg` in detections/tracks logs.

### Phase B — Multi-Look Ghost Suppression
- Add K-of-N look confirmation before tracker.
- Add tuneable gates and diagnostics counters.

### Phase C — Adaptive Tracking Scan
- Add `adaptive_track` mode:
  - dwell around predicted track azimuths,
  - periodically sweep sector for new entrants.

### Phase D — Calibration + LUT
- Add command-angle and monopulse-bias LUT calibration flow.
- Use LUT in runtime compensation.

## Success Criteria
1. Higher detection probability at off-boresight angles versus fixed beam.
2. Lower false/phantom detection rate on Radar Screen under identical scene.
3. More stable track continuity across full scanned sector.
4. No frame-rate collapse relative to current baseline.

## Suggested Initial Parameters (for first live tests)
- Sector: `[-30, +30]` deg
- Step: `5` deg
- Dwell: `1` frame/step
- Refresh: every frame in sweep mode
- Multi-look: `N=3, K=2`

## Open Decisions
1. Maximum safe steering rate at your current chirp/frame timing.
2. Whether to prioritize full-sector search or track-centric revisit.
3. How aggressive confidence gating should be at sector edges.

## Deliverables for first implementation pass
- `scan_scheduler.py` module
- Beam command integration hook in hardware path
- Angle compensation in pipeline output
- GUI controls + beam overlay
- Log schema update (`beam_deg`, `scan_mode`, look index)
- Tuning guide in `Playground/README.md`
