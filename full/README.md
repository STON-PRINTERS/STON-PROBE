# STON-PROBE

Force-sensing endstop firmware for 3D printers.

**Hardware:** QT Py SAMD21 + NAU7802 Load Cell ADC

## Features

- Median + Savitzky-Golay filtering (configurable 1-9 samples)
- Threshold triggering with hysteresis
- Two-pulse configuration system (filter mode + threshold multiplier)
- Stuck/zero value detection with auto-healing
- Hardware watchdog protection
- Flash storage for settings
- Serial console for tuning and diagnostics

## Wiring

| QT Py | Connection |
|-------|------------|
| A6 | Endstop output → printer endstop input |
| A7 | Tare input ← button or printer GPIO |
| STEMMA QT | NAU7802 (I2C) |

## LED Status

| Color | State |
|-------|-------|
| Red (startup) | Initializing |
| Dim Green | Ready |
| Blue | Triggered |
| White | Taring |
| Orange | Overload |
| Purple | Waiting for pulse 2 |
| Red (flashing) | Healing |
| Red (solid) | Fault |

## Serial Commands (115200 baud)

| Command | Description |
|---------|-------------|
| `tare` | Zero the sensor |
| `stream` | Toggle live data output |
| `debug` | Toggle human-readable format |
| `status` | Show current state and settings |
| `pos <value>` | Set positive threshold |
| `neg <value>` | Set negative threshold |
| `median <1-9>` | Set median filter size (odd) |
| `savgol <0-9>` | Set Savgol filter size (0=off, odd) |
| `save` | Save settings to flash |
| `reset` | Reboot |
| `help` | List commands |

## Two-Pulse Configuration

From Klipper/gcode, send timed pulses to the tare pin to configure filter and sensitivity.

**Single short pulse (<120ms)** = tare only

**Long pulse + second pulse** = set filter mode + threshold multiplier, then tare

### Pulse 1: Filter Mode (120-200ms)

| Duration | Median | Savgol | Delay |
|----------|--------|--------|-------|
| 120-139ms | 3 | 0 | ~25ms |
| 140-159ms | 3 | 3 | ~37ms |
| 160-179ms | 5 | 5 | ~50ms |
| 180-199ms | 7 | 7 | ~62ms |
| 200+ms | 9 | 9 | ~75ms |

### Pulse 2: Threshold Multiplier (100-400ms)

Linear interpolation from 0.75x to 2.0x:

| Duration | Multiplier |
|----------|------------|
| 100ms | 0.75x |
| 175ms | 1.0x |
| 250ms | 1.25x |
| 325ms | 1.75x |
| 400ms | 2.0x |

## Filter Response Times

At 80 SPS (12.5ms per sample):

```
Delay = ((median-1)/2 + (savgol-1)/2) × 12.5ms + 12.5ms
```

| Median | Savgol | Samples Delay | Time |
|--------|--------|---------------|------|
| 1 | 0 | 0 | ~12ms |
| 3 | 0 | 1 | ~25ms |
| 3 | 3 | 2 | ~37ms |
| 5 | 3 | 3 | ~50ms |
| 5 | 5 | 4 | ~62ms |
| 7 | 5 | 5 | ~75ms |
| 7 | 7 | 6 | ~87ms |
| 9 | 7 | 7 | ~100ms |
| 9 | 9 | 8 | ~112ms |

## Threshold Multiplier

The multiplier scales both positive and negative thresholds:

```
effective_threshold = base_threshold × multiplier
```

**Range:** 0.75x to 2.0x (via two-pulse system)

**Via serial:** Set base thresholds directly with `pos` and `neg` commands, then `save`.

**Default thresholds:**

| Parameter | Value |
|-----------|-------|
| Positive (compression) | 30000 |
| Negative (tension) | 15000 |
| Multiplier | 1.0x |

**Effective range with multiplier:**

| Multiplier | Effective Pos | Effective Neg |
|------------|---------------|---------------|
| 0.75x | 22500 | 11250 |
| 1.0x | 30000 | 15000 |
| 1.5x | 45000 | 22500 |
| 2.0x | 60000 | 30000 |

## Overload Thresholds

| Parameter | Value |
|-----------|-------|
| Overload positive | 400000 |
| Overload negative | 50000 |
| Hysteresis | 10% |

## Recovery Behavior

| Condition | Action |
|-----------|--------|
| 10 identical readings | Enter healing mode |
| 3 consecutive zeros | Enter healing mode |
| I2C hang | Watchdog reset (2s) |
| Healing fails 5x | Wait for power cycle |

## License

GPL-3.0
