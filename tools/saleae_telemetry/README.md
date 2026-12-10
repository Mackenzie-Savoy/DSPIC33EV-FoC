# Saleae telemetry decoder

Decodes the binary frames the firmware streams from the ADC interrupt (format in `inc/uart1.h`).

## Hookup
- Channel 0 -> **TP4** (RB5), UART TX. The same stream is also on RC1.
- Ground -> a **DGND** test point.
- TP4 is on the non-isolated side: with the inverter powered, run the laptop on battery or use a USB isolator.

## Logic 2 setup
1. Extensions panel -> "Load Existing Extension" -> pick `extension.json` in this folder.
2. Sample digital at >= 25 MS/s.
3. Add **Async Serial**: channel 0, **3000000** bit/s, 8 bits, 1 stop bit, no parity, LSB first, non-inverted.
4. Add **Apple FOC Telemetry** with the Async Serial analyzer as its input.
5. Data table -> export to CSV, then `python telemetry_summary.py export.csv`.

## Columns
| Column | Meaning |
|---|---|
| `seq`, `dropped` | frame counter, frames lost since the previous one |
| `tick` | PWM tick (low 16 bits) |
| `hall`, `locked`, `cal` | raw hall state; 1 when the field is locked to forward hall edges; 1 once current offsets are calibrated |
| `ia`/`ic`, `id`/`iq` | phase A/C and d/q currents in ADC counts |
| `*_A` | the same in amps (48.8 mA per count: INA240A4, 0.5 mOhm, 10-bit ADC on 5 V) |
| `theta_f_deg` | applied field angle (electrical) |
| `theta_q_deg` | estimated rotor q-axis angle (electrical) |
| `amp` | voltage amplitude command |

`id`/`iq` are measured against the q axis at the 305 deg field angle from the sweep.
Positive `id` means the current lags that axis; negative means it leads.
