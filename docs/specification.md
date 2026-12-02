# Specification: terrain traversability for a UGV, with a stereo camera, proprioceptive ground truth and fuzzy logic

Draft 0.3. It turns the project presentation ("Estimativa de Trafegabilidade de Terreno
para UGV", Fuzzy Logic course, PUC-Rio) into a build plan, and connects it to the systems
that already exist and are used as they are: the drone relay (`dji-relay`) and the
capture system `ssl-aggregator`. This repository holds the new parts: the Pi-side
logger, the analysis that builds the label, and the models.

Items marked **[VERIFY]** are open and must be confirmed before they are relied on.
Section numbers of the form "relay spec 10.2" refer to `dji-relay/docs/specification.md`.
Decisions are numbered **TD1, TD2, ...**, open items **TV1, TV2, ...** (section 12),
tests **TT1, TT2, ...** (section 13).

---

## 1. Goal

Estimate how hard a stretch of terrain is for the robot to cross, before crossing it,
from the robot's own stereo camera.

- **Output:** a traversability index **T ∈ [0, 1]** for the region in front of the robot
  (the ROI).
- **Model inputs:** descriptors of the ROI from the robot's stereo camera: appearance
  (texture, vegetation), 3D geometry (inclination, 3D roughness) and the confidence of the
  stereo match.
- **Training label:** not a human judgement but the robot's physical response when it
  later crosses that same stretch, combined by a hierarchical fuzzy system (section 7).
- **Models:** three ANFIS models with growing inputs (M1 monocular, M2 stereo, M3 stereo +
  confidence), an expert barrier for obstacles, and baselines (CNNs, regression,
  boosting). Section 8.

Research questions (from the presentation):

1. Does the fuzzy label agree with the observed difficulty better than a linear weighted
   sum of the same signals?
2. Do stereo geometry and stereo confidence improve the estimate over appearance alone?
3. Does an ANFIS with readable rules perform comparably to CNNs?

## 2. Roles of each data source

| Role | Source |
|---|---|
| **Model input** (what the model sees) | Stereo pairs from the PlayStation Eye on the robot, recorded by the Raspberry Pi 5 |
| **Real displacement of the robot** (ground truth, immune to wheel slip) | The drone, overhead: the robot's position in each frame, located by SSL-Vision and corrected for the drone's own motion with static references on the ground (section 6) |
| **Wheel speed** | The robot's encoders |
| **Slip** (label, mobility) | slip = 1 − v_real / v_wheels, with v_real from the drone and v_wheels from the encoders, over windows of about 1–2 s |
| **Current residual ΔI** (label, mobility) | Motor currents [VERIFY: not in the current telemetry, section 4.2] |
| **Vibration and inclination** (label, severity) | The robot's IMU: RMS of a_z; pitch and roll [VERIFY: a_z and the pitch/roll rates are not in the current telemetry] |
| **Distance association Δs = d_ROI** | The distance travelled, from the drone trajectory: the image of frame *t* is labelled with the response measured when the robot has travelled d_ROI to the observed stretch |
| **Monitoring and drone motion diagnostics** | The drone's telemetry, all of it (73 keys, including aircraft and gimbal attitude) |

The drone's images do not go into the model; only the robot's stereo camera does.

## 3. Architecture

```
                          ┌──────────── robot (UGV) ─────────────────────────────┐
                          │ STM32F103: encoders, IMU, currents, battery, LED      │
                          │   UART TX ──┬──> ESP8266 ──(2.4 GHz, multicast)──┐    │
                          │             └──> Raspberry Pi 5 (UART RX)        │    │
                          │                   + PlayStation Eye (USB 3.0)    │    │
                          │                   + Hailo (PCIe), SSD (USB 3.0)  │    │
                          │                   records stereo + UART, one clock    │
                          └──────────────────────────────────────────────────┼────┘
                                                                             │
 DJI Mini 3 Pro ──O3 5.8 GHz──> RC-N1 ──USB──> phone (dji-relay app)         │
   overhead, gimbal at nadir                      │ 5 GHz Wi-Fi              │
                                                  ▼                          ▼
                     access point (OpenWrt, 192.168.5.1): 5 GHz ch. 36 + 2.4 GHz
                                                  │ Ethernet
                                                  ▼
 PC: drone_logger (live video + drone telemetry) ── v4l2loopback ──> SSL-Vision
     robot_logger (robot telemetry, multicast)        vision_logger (detections)
     PostgreSQL (robot_data)

 On the ground, in the drone's view: the moving robot and three static references
 (two parked robots and a printed board), each with an SSL pattern.
```

- **TD1 (decided):** the STM32's telemetry goes both to the ESP8266 (as today, to the
  PC) and to the Pi by UART. The STM32's TX line can drive both receivers. The Pi
  records the stereo frames and the UART stream on the same clock.
- **TD2 (decided):** the drone is the overhead ground-truth camera, through the existing
  relay and SSL-Vision pipeline (`dji-relay`'s specification).
- **TD3 (decided):** three static references in the drone's view: two parked robots and
  one printed SSL pattern board.

## 4. Hardware

### 4.1 Robot

- Differential drive: 2 driven wheels at the front + a caster. STM32F103, PID per wheel.
- Proprioceptive sensors: encoders, IMU (3-axis accelerometer and gyroscope), motor
  currents, battery voltage.
- ESP8266 on the 2.4 GHz network (2.4 GHz only; WPA2, not WPA3).
- An orange LED on top toggles every 1 s (camera sync, as in `ssl-aggregator`).
- An SSL pattern on the top plate, seen by the drone.
- Planned speed: about 0.5 m/s.

### 4.2 Robot telemetry: what exists and what is missing

The current wire format (`ssl-aggregator`, `robot_logger`) is ASCII at 100 Hz:
`>Speed:<packet_id>,<f0>,...,<f6>,<led>` with wheel speeds (encoders, mm/s), wheel
setpoints, `imu_accel_x`, `imu_accel_y`, `imu_gyro_z` and the LED state.

Missing for the label (section 7):

| Needed | For |
|---|---|
| `imu_accel_z` | Vibration (RMS of a_z) |
| `imu_gyro_x`, `imu_gyro_y` (or the pitch and roll angles) | Inclination (pitch, roll) |
| Motor currents (left, right) | Current residual ΔI |
| Battery voltage | Normalising the current; monitoring |

- **TD4 (decided):** extend the STM32 packet with these fields, keeping `packet_id` and
  the LED state. This changes the firmware (the author's own), `robot_logger`'s parser
  and the `robot` table (`ssl-aggregator`), in a phase of their own (P3, section 14).
- **TV1:** 100 Hz may be too slow for vibration on gravel (a 50 Hz Nyquist limit). The
  UART link to the Pi could carry the IMU at a higher rate than the ESP8266 path. To be
  decided after a first measurement of the vibration spectrum.

### 4.3 Stereo camera: PlayStation Eye (PS4 Camera)

- Baseline about 8 cm; two images of 640×400, recorded at 30 fps (TD10, section 5).
- **Connection and firmware (TV2, answered on the bench):** a CUH-ZEY2 through the Sony
  "PlayStation Camera Adaptor" (USB 3.0). At every power-up it shows as `05a9:0580`
  ("USB Boot"); `ps4eye_init.py` with `firmware.bin` from the `ps4eye` project
  (github.com/ps4eye/ps4eye) loads the firmware into the camera's RAM (nothing is
  flashed), and it comes back as `05a9:058a` ("USB Camera-OV580"), a standard UVC camera
  (`/dev/video0` on the Pi). The 2014 firmware, taken from a first-generation camera,
  works on the CUH-ZEY2.
- **Modes (TV3, answered):** YUYV only, both images side by side in one frame:

  | Frame | Frame rates (fps) | Content |
  |---|---|---|
  | 3448×808 | 60, 30, 15, 8 | two 1280×800 images |
  | **1748×408** | 120, **60**, 30, 15, 8 | a 48-px data column, then the left image (x 48–687) and the right image (x 688–1327), 640×400 each, then smaller copies |
  | 898×200 | 240, 120, 60, 30 | two 320×192 images |

  1748×408 at 60 fps: 600 frames captured with none lost (on a 2.4 A power bank, with
  under-voltage; to be repeated on the official supply, TT1).
- **Exposure (TV4, answered):** V4L2 offers only `auto_exposure` = Auto (0) or Shutter
  Priority (2); `exposure_time_absolute` is inactive and refuses writes (the UVC driver
  allows it in Manual only, which the camera does not offer), and the `gain` control has
  no visible effect. But **Shutter Priority freezes the exposure in use**: with a partial
  change of light, the image stayed at the new brightness (126 → 68 for 38 s), while in
  Auto the same dimmer light gave 96: the camera had raised its exposure. (The light was a
  smart RGB bulb, which flickers through colours for a few seconds after being switched
  on; the short dips seen then come from the bulb, not from the camera.) The exposure
  value cannot be read back. White balance is locked by
  `white_balance_automatic=0` and `white_balance_temperature` (2800–6500 K).
- **TD8 (decided by these results): exposure lock procedure**, at every power-up and before
  every session, under the session's light: firmware load; white balance manual at a fixed
  temperature; `auto_exposure=0` (Auto) streaming for a few seconds; then
  `auto_exposure=2` (Shutter Priority), which keeps that exposure until the camera is
  powered off. A new lock is needed when the light changes (sun ↔ shade sessions).
- The metadata column of each frame does not carry a usable exposure value (no byte
  tracks the brightness).

### 4.4 Raspberry Pi 5 (8 GB) + Hailo (26 TOPS)

- Raspberry Pi OS 64-bit; on the 5 GHz network for monitoring and data transfer.
- The Hailo board takes the Pi 5's single PCIe lane, so recording goes to a **USB 3.0
  SSD**, not NVMe.
- The Pi 5 has no hardware video encoder. Stereo matching needs images without lossy
  artefacts, so the pairs are recorded raw (TD5, below).
- **TD6 (decided):** the Hailo runs nothing during the collection. The models are trained
  and evaluated later on the PC, from the recorded images.
- Power: 5 V / 5 A (27 W) for the Pi 5, from a DC-DC converter on the robot's battery,
  separate from the motors.

### 4.5 Drone and PC

As in `dji-relay`'s specification: DJI Mini 3 Pro, RC-N1, phone with the relay app,
live 1920×1080 H.264 at 30 fps into SSL-Vision, 4K recording on the microSD, all the
drone's telemetry in the `drone` schema.

### 4.6 Network

A dedicated access point: 5 GHz on channels 36–48 for the phone and the Pi (away from the
drone's 5.8 GHz link); 2.4 GHz on a fixed channel (1, 6 or 11, 20 MHz) for the ESP8266,
WPA2. The PC on Ethernet with a fixed address, entered in the relay app.

- **IGMP snooping off** (or an access point without it). On the OpenWrt access point
  tried first, with snooping and its querier on, the robot's multicast stopped reaching
  the PC for about 2 min every 6 min 24 s, each time right after one of the access
  point's IGMP queries, although the PC answered every query (E5 and a 12-min check).
  On an access point without snooping, 12 min with no packet lost.

## 5. Recording on the Pi

- **TD10 (decided): 30 fps, only the two 640×400 images.** From each 1748×408 frame
  (captured at 30 fps) the logger keeps the left (x 48–687) and right (x 688–1327)
  images in YUYV, 1280×400×2 bytes = 1.02 MB per frame, **about 31 MB/s, 1.8 GB per
  minute**; the data column and the smaller copies are dropped. At 0.5 m/s the robot
  moves 1.7 cm between frames, the label is computed over 1–2 s windows and the drone
  records 30 fps: 60 fps would add data, not precision. (The presentation's 60 fps is
  changed accordingly.)
- Storage: the Pi's microSD (32 GB, SDR104) wrote 46.6 MB/s sustained (1 GB in 23 s), so
  it takes 31 MB/s with some margin, but holds only about 11 min of recording. A USB 3.0
  SSD is used for the collection (P7).
- **TD5 (proposed):** raw frames (the two images, TD10) to the SSD, or to the microSD for
  bench tests, plus a metadata file per session:
  - for each frame: index, the V4L2 buffer timestamp (`CLOCK_MONOTONIC`), the frame
    sequence number from the driver (to count drops);
  - for each UART packet: the receive time on the same clock, `packet_id`, the fields.
- Each session in its own folder, named with its UTC start, as the other loggers do.
- **TD7 (decided):** the Pi-side logger lives in this repository.
- **TD9 (decided):** the Pi-side logger is written in Python (numpy, the V4L2 tools); the
  rate (60 stereo frames/s written raw, 100 telemetry packets/s) does not need C++.

## 6. Ground truth from the drone

### 6.1 Static references

- Three references with SSL patterns, fixed during a session: two parked robots (motors
  off) and one printed board.
- On both sides of the track, spread across the drone's view, **above the vegetation**
  (on stands where needed), at about the same height as the moving robot's top plate.
- Their mutual distances are measured with a tape at the start of each session. The
  world frame is defined by them: origin at reference A, x-axis towards reference B.

### 6.2 Per-frame correction of the drone's motion

The drone drifts, turns and changes height slightly while hovering. In each live frame:

1. SSL-Vision gives the positions of the three references and of the moving robot
   (in its own field coordinates, from its fixed calibration).
2. The transform that maps the three detected reference positions to their known world
   positions is fitted (a similarity, or an affine transform with three points).
3. The same transform is applied to the moving robot.
4. Frames where a reference is not detected are flagged; the correction then uses the
   two remaining references (a similarity), or the frame is left out.

The drone and gimbal telemetry (about 5–6 Hz) is too slow for a per-frame correction; it
is kept for diagnostics and as a fallback.

### 6.3 Trajectory, speed and distance

- The corrected positions (30 fps) are smoothed; the real speed v_real and the
  distance travelled s(t) come from windows of about 1–2 s.
- Order of magnitude [VERIFY in TT5]: at 10 m height a live pixel covers about 8 mm; with
  about 1 cm of position noise, v_real over 1 s has about 3 % error at 0.5 m/s, about 1 %
  over 2 s.
- Times: the drone frames are on the PC clock through the clock beacons (this
  repository, spec 10.2); the encoders are aligned through Stage 1 (LED edges seen by the
  drone ↔ `packet_id`).

## 7. Training label (from the presentation)

- Hierarchical Takagi-Sugeno fuzzy system, 27 rules: **T = F(Severity, Mobility)**.
  - **Severity** (topography): vibration (RMS of a_z) and inclination (pitch and roll).
  - **Mobility loss**: slip (section 2) and the current residual ΔI.
- Compared with a linear weighted sum of the same inputs.
- **Distance association:** frame *t* of the stereo camera is labelled with the response
  measured when the robot reaches the stretch it observed at *t*, that is, after it has
  travelled d_ROI, measured with the drone's s(t).

## 8. Models and evaluation (from the presentation)

- M1 monocular (texture, vegetation), M2 stereo (+ inclination, 3D roughness), M3 stereo
  + confidence; ANFIS (Takagi-Sugeno, rules by FCM). Expert barrier: hand-written rules for
  obstacles the robot cannot cross; T_final = max(ANFIS, barrier).
- Baselines: CNNs (from the Deep Learning work), regression, boosting.
- Leave-session-out cross-validation. Label validation with independent raters and
  stuck events.
- Metrics: MAE, RMSE, Spearman for T; F1 on bands fixed before the results; barrier
  detection versus false alarms; results per surface and per lighting (sun, shade).

## 9. Time chain

| Clock | Mapped to | How |
|---|---|---|
| Phone (`elapsedRealtimeNanos`) | PC (`CLOCK_REALTIME`) | Clock beacons, local fit; < 1 ms (relay spec 10.2) |
| Drone frames | PC | Through the phone's callback time (relay spec 10.2) |
| Robot (`packet_id × 10 ms`) | PC | Stage 1: LED edges seen by the drone ↔ `led_state` in the telemetry |
| Pi (`CLOCK_MONOTONIC`): stereo frames and UART packets | Robot (`packet_id`) | Both recorded by the Pi on one clock: each stereo frame is placed between the UART packets received around it |

So every stereo frame gets a `packet_id` time, then a PC time, and is comparable with the
drone's trajectory and the encoders.

- The PC clock is not synchronised by NTP during a capture (relay spec 11.4).
- **TV7:** the UART receive latency on the Pi and the frame timestamp latency of the
  PS4 Eye: to be measured (TT4), since they shift the stereo frames against `packet_id`.

## 10. Collection protocol (per session)

1. PC: NTP off (`sudo timedatectl set-ntp false`); loggers and SSL-Vision running.
2. References placed, above the vegetation, distances measured and written down.
3. Drone: preset for the light (Sun or Shade), manual focus locked at the flight height,
   gimbal at nadir, 4K recording on, live streaming on; hover at the chosen height (TT5).
4. Pi: capture running, exposure locked, UART stream received.
5. Robot: straight runs at about 0.5 m/s over one surface; the LED visible to the drone.
6. Surfaces (presentation): pavement, short grass, gravel, tall grass, wet soil; sun and
   shade; approaches to obstacles.
7. Afterwards: NTP back on, 4K files copied (QuickTransfer), Pi session copied.

## 11. Analysis pipeline (to be built)

1. Existing: drone frame times (relay 10.2), Stage 1 (robot ↔ camera), SSL-Vision
   detections.
2. New: reference-based correction of the drone's motion (6.2), trajectory, v_real,
   s(t) (6.3).
3. New: slip, vibration, inclination, ΔI per window; the fuzzy label T; the linear-sum
   label for comparison.
4. New: stereo frames ↔ `packet_id` ↔ PC time (9); distance association; ROI descriptors.
5. New: models and evaluation (8).

## 12. Open items

| # | Question | How |
|---|---|---|
| TV1 | IMU rate needed for vibration (100 Hz or higher over UART) | First vibration spectrum on gravel |
| TV7 | Latencies of the Pi's UART and frame timestamps | TT4 |
| TV8 | Flight height, marker size, detection in vegetation | TT5 (the relay's E9, extended) |

## 13. Tests and acceptance criteria

- **TT1 Pi + PS4 Eye capture (bench, official power supply):** 10 min at 30 fps, the two
  images written to the microSD (TD10). *Accept:* no dropped frames (driver sequence), no
  under-voltage (`vcgencmd get_throttled`), exposure stays fixed after the lock
  procedure (TD8), the write rate keeps up for the whole run.
- **TT2 UART on the Pi (bench):** 10 min of the STM32 stream. *Accept:* no `packet_id`
  gaps; the same packets as `robot_logger` receives over Wi-Fi (except Wi-Fi losses).
- **TT3 Stereo calibration:** checkerboard. *Accept:* reprojection error below 0.5 px
  [VERIFY the threshold]; measured baseline about 8 cm.
- **TT4 Pi time chain:** an event seen by the stereo camera and felt by the IMU (a tap on
  the robot, or a step in front of the camera while starting). *Accept:* frame ↔
  `packet_id` offset measured and stable within one frame (17 ms).
- **TT5 Drone ground truth (extends the relay's E9):** at 2–3 heights, the three static
  references and the robot. *Accept:* detection rates of each; position noise of the
  references after the correction of 6.2; flight height and marker size chosen from them.
- **TT6 Pilot session:** one short session end to end, from capture to T for each stereo
  frame. *Accept:* every step produces its output, and slip and T are plausible on two
  contrasting surfaces.

## 14. Phases (mapped to the presentation's schedule)

| Phase | Content | Tests |
|---|---|---|
| P0 | This specification; decision TD5 (raw recording) | — |
| P1 | Access point 2.4 GHz, ESP8266; relay E5 (`robot_logger` with the drone) | relay E5 |
| P2 | Pi 5 + PS4 Eye on the bench: firmware, modes, exposure, recording | TT1 |
| P3 | STM32 telemetry extension (TD4) and UART to the Pi; Pi logger | TT2, TT4 |
| P4 | Stereo calibration | TT3 |
| P5 | Drone ground truth outdoors with the references (relay E9 extended) | TT5 |
| P6 | Mounting on the robot; pilot session; analysis steps 11.2–11.4 | TT6 |
| P7 | Collection in batches (presentation phase II) | — |
| P8 | Fuzzy label and models (phase III); analysis and writing (phase IV) | — |
