# STON-PROBE LITE

Minimal force-sensing endstop firmware. 117 lines.

**Hardware:** QT Py SAMD21 + NAU7802 Load Cell ADC

## Features

- Median + Savgol filtering
- Threshold triggering with hysteresis
- Stuck/zero detection → auto reset
- Tare button
- LED feedback

No serial console, no flash storage, no configuration system. Just works.

## Wiring

| QT Py | Connection |
|-------|------------|
| A6 | Endstop output → printer endstop input |
| A7 | Tare input ← button or printer GPIO |
| STEMMA QT | NAU7802 (I2C) |

## LED Status

| Color | State |
|-------|-------|
| Red | Starting up |
| Green | Ready |
| Blue | Triggered |
| White | Taring |

## Customer Tuning

Edit these values at the top of the file and reflash:

```cpp
// THRESHOLDS (raw ADC counts)
// Lower = more sensitive, Higher = less sensitive
#define THRESH_POS   30000   // Compression (nozzle pushing down)
#define THRESH_NEG   15000   // Tension (nozzle pulling up)

// FILTERS (samples)
// Higher = smoother but slower response
// 3 = fast (~25ms), 5 = medium (~40ms), 7 = slow (~55ms)
#define MEDIAN_SIZE  3       // Noise rejection (1, 3, 5, 7, or 9)
#define SAVGOL_SIZE  3       // Smoothing (1, 3, 5, 7, or 9)

// STUCK DETECTION
#define STUCK_MAX    10      // Identical readings before reset
```

## Tuning Guide

**False triggers during printing?**
- Increase `THRESH_POS` and `THRESH_NEG`
- Increase `MEDIAN_SIZE` or `SAVGOL_SIZE`

**Missing touches?**
- Decrease `THRESH_POS` and `THRESH_NEG`

**Slow response?**
- Decrease `MEDIAN_SIZE` and `SAVGOL_SIZE`

**Random resets?**
- Increase `STUCK_MAX`

## Response Time

| Median | Savgol | Delay |
|--------|--------|-------|
| 3 | 3 | ~37ms |
| 3 | 0 | ~25ms |
| 5 | 5 | ~50ms |
| 1 | 1 | ~12ms |

## Recovery Behavior

| Condition | Action |
|-----------|--------|
| 10 identical readings | MCU reset |
| 3 consecutive zeros | MCU reset |

## vs R58

| Feature | R58 | LITE |
|---------|-----|-------|
| Lines of code | 1374 | 117 |
| Serial console | ✓ | ✗ |
| Flash storage | ✓ | ✗ |
| Two-pulse config | ✓ | ✗ |
| Watchdog | ✓ | ✗ |
| Healing mode | ✓ | Reset |
| Filter latency | Same | Same |

Use R58 if you need runtime tuning or diagnostics. Use LITE for production units with known-good settings.

## License

GPL-3.0
