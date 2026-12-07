# SynapSense

Wrist-worn seizure detection and alerting — Embedded Challenge, Fall 2026.
Educational prototype, not a medical device.

The wearable watches wrist movement for the pattern of a generalized
tonic-clonic seizure (sustained, rhythmic, high-energy jerking), warns the
wearer with the on-board LED, and sends a Bluetooth notification to a phone.
To save the battery it switches itself off when it lies still with no phone
connected, and wakes up again when it is moved.

## Build and upload

Board: Seeed Studio XIAO nRF52840 **Sense**, PlatformIO, "MBED over Arduino".

```
pio run -t upload        # build and flash (or the Upload button in VS Code)
pio test -e native       # unit tests of the detector and the sleep logic, run on the PC
```

If an upload ever fails, double-press the reset button and upload again.

## How to use it

| LED | Meaning |
|---|---|
| Short blue flash every 4 s | Monitoring (double flash = phone connected) |
| Fast red blink | Warning: convulsion-like movement for ~5 s. Hold still to cancel. |
| Solid red | Alert: it continued for ~10 s. Notification sent. |
| Slow red blink | The movement ended; cooling down for ~30 s |
| Red/blue alternating | Device fault (sensor not responding) |
| No light at all | Asleep to save the battery. Move the device to wake it. |

Phone: open **nRF Connect**, connect to **SynapSense**, open the service
`7e5a0001-…`, and enable notifications on "Seizure alert status". Its text
changes to e.g. `WARNING 5.9Hz`, `ALERT #1 87% 12s` (event number, confidence,
duration), `END #1 28s`, `NO MOVEMENT #1`, `CANCELLED`, `FAULT: SENSOR`.
Writing `01` to "Write 01 to dismiss" acknowledges an alert. The standard
Battery Service shows the battery level.

A connected phone keeps the device awake. While the device is asleep the phone
cannot find it: move the device first, then connect and enable notifications
again.

To trigger it for a demo: shake the wrist quickly and continuously (about
4–6 times per second) for at least 12 seconds. If the LED is dark, the device
is asleep: move it and wait for the blue flash before starting.

## Power saving

On battery the device goes into deep sleep (nRF52840 System OFF) once all of
the following have been true for 30 seconds without interruption:

- no phone is connected over Bluetooth,
- no USB power is present (a charger counts, even with no terminal open),
- the device is still: no accelerometer axis moves more than 0.04 g away from
  its resting value and no axis rotates faster than 8 dps,
- the detector is in `MONITORING` — a warning, an alert and the 30 s cool-down
  after an event all keep the device awake,
- the sensor is delivering samples and there is no fault.

In deep sleep the processor, Bluetooth, the LED and the gyroscope are off.
Only the accelerometer keeps running, at 12.5 Hz, and raises an interrupt when
the acceleration changes by about 0.06 g. That interrupt, or plugging in USB,
restarts the processor; the firmware then boots normally, with 52 Hz sampling
and Bluetooth advertising.

What this means in practice:

- **Nothing is analysed during sleep.** The first movement of a seizure wakes
  the device, but the detector starts from an empty data window (4.9 s to fill)
  after the restart, so an alert comes later than the 10–12 s it takes when the
  device is awake. The extra time has not been measured.
- **Waking up is a restart.** Event numbers begin again at #1, the stored data
  window of the last alert is lost, and console settings return to their
  defaults.
- **Sleep only happens with no phone connected**, that is, when an alert could
  only be shown by the LED anyway. After waking, the phone has to connect and
  enable notifications again.
- **An alert that was never dismissed does not block sleep.** Once the
  cool-down is over and the detector is back in `MONITORING`, the 30 s timer
  runs as usual.

Settings, all in `include/app_config.h`:

| Setting | Default | Meaning |
|---|---|---|
| `kAutoSleepEnabled` | `true` | Turns the whole feature on or off |
| `kIdleSleepMs` | 30000 | How long everything must stay quiet before sleeping |
| `kIdleAccelLimitG` | 0.04 | Acceleration change that counts as movement while awake |
| `kIdleGyroLimitDps` | 8 | Rotation that counts as movement while awake |
| `kWakeThreshold` | 2 | Wake-up threshold of the sensor, in steps of 31.25 mg |
| `kRequireEventAcknowledgementBeforeSleep` | `false` | `true` = stay awake after an alert until the phone dismisses it |
| `kSleepPrepareTimeoutMs` | 4000 | Gives up on going to sleep if the preparation takes longer |

Status of this feature: it builds for the board, and its decision logic (the
30 s timer, what blocks sleep, movement tracking) is covered by 10 of the 27
unit tests that run on the PC. **On the hardware it has not been verified yet:**
the sleep current has not been measured and waking up by movement has not been
confirmed.

## How it works

```
IMU data-ready interrupt (52 Hz)
      | semaphore
[sampler thread] --mutex-protected 256-sample window--> [processing thread]
   highest priority                                          | mail queue
                                                        [alert thread] --> LED, BLE
                                                             | still for 30 s, no phone, no USB
                                                        park both workers, arm the IMU
                                                        wake-up interrupt, System OFF
[main thread] supervisor: feeds the hardware watchdog only while all three run
```

1. **Acquire** (`src/imu_lsm6ds3.cpp`, `src/sampler_task.cpp`). The LSM6DS3TR-C
   is configured over I2C for 52 Hz, ±16 g, ±2000 dps, low-power mode. It
   raises an interrupt per sample; the sampler thread reads the 12-byte sample
   and stores it in a rolling 4.9 s window.
2. **Features** (`lib/synapsense_core/features.cpp`). Every 1.23 s the newest
   window is analysed: gravity and gyro offset are removed, a Hann window and
   an FFT give the power spectrum of each axis, and from it the energy in the
   2.5–8 Hz "clonic" band, the share of movement in that band, rhythmicity,
   continuity, and the same for the gyroscope.
3. **Classify** (`lib/synapsense_core/seizure_detector.cpp`). Each feature is
   mapped to 0–1; the window score is the weakest one (all must agree). A
   state machine then requires persistence:
   `MONITORING → SUSPECT → PRE-ALERT → ALERT → RECOVERY`, with hysteresis
   (trigger 60, reset 30), a cancel period, and a cool-down so one event gives
   one alert. Stiffening tremor (8–20 Hz) seen just before the jerking raises
   the confidence (tonic → clonic sequence).
4. **Alert** (`src/alert_task.cpp`, `src/ble_link.cpp`, `src/status_led.cpp`).
5. **Sleep** (`lib/synapsense_core/idle_policy.h`, `src/power_manager.cpp`).
   The sampler thread notes the time of the last movement on every sample. The
   alert thread runs the 30 s timer and, when it expires, asks the two worker
   threads to park. The processing thread stops first; then the sampler thread,
   the only one that talks to the sensor, switches the gyroscope off and sets
   the accelerometer to 12.5 Hz, ±2 g with a latched wake-up interrupt on INT1.
   After that the alert thread stops Bluetooth and the LED, the microphone
   supply is switched off, the unused on-board flash is put into deep
   power-down, RAM retention is switched off, and the chip enters System OFF
   with the INT1 pin as its wake-up source. A phone connecting, USB power or a
   movement during these steps cancels the sleep and normal sampling resumes;
   at the very last step the chip resets instead. The parked threads keep
   reporting to the supervisor, so the watchdog is fed until the chip powers
   down.

All detector thresholds are in `lib/synapsense_core/detector_config.h`;
hardware, RTOS and power-saving settings are in `include/app_config.h`.

## Collecting data and tuning

```
~/.platformio/penv/bin/python tools/record.py walking 120   # record 120 s
python3 tools/analyze.py                                    # replay all recordings
python3 tools/analyze.py --trace data/walking_*.csv         # features of every window
```

`analyze.py` runs the recordings through the same detector code as the board,
so a threshold change can be checked against every recording in seconds.
Recordings live in `data/` (the two from 2026-11-26 were taken at ±8 g and
rescaled to the current ±16 g range). USB power keeps the device awake, so
recording is not interrupted by the power saving.

### Results on the recordings (one wearer, 2026-11-30)

Replay through the detector with the current thresholds. A window counts as
evidence at score 60; three such windows give the warning, seven the alert.
The power-saving change did not touch the detector; replaying the recordings
again on 2026-12-07 gave the same results.

| Recording | Length | Highest window score | Outcome |
|---|---|---|---|
| Resting, walking, jogging, eating, waving | 15–124 s each | 0 | no reaction |
| Typing | 124 s | 12 | no reaction |
| Tooth brushing | 124 s | 33 | no reaction |
| Hand washing | 62 s | 44 | no reaction |
| Clapping | 31 s | 45 | no reaction |
| Gentle shaking (0.6–1.2 g, 80–140 dps in band) | 20 s | 100 | **alert** |
| Medium shaking | 20 s | 100 | **alert** |
| Vigorous shaking | 25 s | 100 | **alert** |
| Stiffening, then jerking (tonic → clonic) | 10 s + 30 s | 100 | **alert**, sequence recognised |

With the first set of thresholds no everyday activity raised an alert either,
but clapping and hand washing each reached the warning stage once (cancelled
after 4–7 s) and typing twice reached the internal suspect stage. The
recordings showed why, and the thresholds were moved accordingly:

- Tooth brushing is rhythmic and inside the clonic band; what sets it apart is
  its small amplitude, above all in rotation (at most 52 dps against 82 dps
  for the gentlest shake).
- Clapping and hand washing are as large as a shake, but a quarter or more of
  their movement is slow arm motion below the band (band ratio at most 0.73
  against 0.90 or more for every shake).

Serial console (115200 baud): `s` status (including a power line: automatic
sleep on or off, USB present, time since the last movement), `R`/`r` raw
stream on/off, `F`/`f` feature stream on/off (Teleplot format), `e` data
window of the last alert, `W` watchdog self-test, `p`/`P` automatic sleep off
/ on until the next restart.

## Measured on the board

Measured on 2026-11-30 with the firmware as it was before power saving was
added, and not repeated since. Only the memory figures are from the current
build.

| | |
|---|---|
| Sampling | 52 Hz nominal, 53.9 Hz measured (sensor tolerance); 0 missed samples, 0 I2C errors |
| Sampler thread | at most 0.53 ms per 19 ms sample period |
| Feature extraction + classifier | 7.3 ms per 1.23 s window |
| Alert thread | under 0.12 ms per 100 ms pass |
| Time to alert | 7 s after the first suspicious window, which itself needs about 5 s of continuous shaking: roughly 10–12 s in total (three live recordings on 2026-11-30; replay with the current thresholds gives the same times) |
| Live shake, current thresholds | warning, then alert 4.7 s later (9 s after the first suspicious window), end of event and "no movement" reported; every window scored 100 |
| Watchdog | resets the board 8 s after the supervisor is hung on purpose |
| Memory | 36 % RAM, 42 % flash |

## Known limitations

- Thresholds were set from recordings of a single wearer and from simulated
  (voluntary) shaking. No real seizure data was available, and another
  person's everyday movements may differ.
- The power saving has not been verified on the hardware: sleep current,
  waking up by movement, and how much later an alert comes when a seizure
  starts while the device is asleep are all unmeasured.
- BLE was verified with nRF Connect on a phone on 2026-11-30: the alert text
  followed the board (warning, alert, end of event). Dismissing an alert by
  writing `01` from the phone has not been tried yet.
- The ArduinoBLE library keeps the CPU about 80 % busy in its own background
  thread, so the chip rarely sleeps while it is awake and advertising or
  connected. Functionally harmless, but it costs battery life whenever the
  device is not in deep sleep, in particular all the time a phone is connected.
- The battery reading has not been checked against a real battery.
- Rhythmic everyday activities in the same band (tooth brushing, clapping,
  hand washing) stayed below the warning stage in the recordings, but a more
  vigorous version could still reach it; holding still for a few seconds
  cancels a warning before any alert is sent.
