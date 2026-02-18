# STON-PROBE

Open-source force-sensing endstop firmware developed for the **STōN-WoLF** 3D printer by [STōN-3D](https://ston-3d.com).

**Hardware:** QT Py SAMD21 + NAU7802 Load Cell ADC

Two firmware variants are available depending on your needs:

| | [LITE](lite/) | [FULL](full/) |
|---|---|---|
| Lines of code | 117 | 1374 |
| Serial console | ✗ | ✓ |
| Flash storage | ✗ | ✓ |
| Two-pulse config | ✗ | ✓ |
| Watchdog | ✗ | ✓ |
| Healing mode | Reset | ✓ |

**Use LITE** if you have known-good settings and just want it to work.  
**Use FULL** if you need runtime tuning, diagnostics, or remote configuration from your printer.

## License

GPL-3.0
