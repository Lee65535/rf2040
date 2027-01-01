# 1.0.0 reader simulation

Run `ngspice -b reader.cir` for a single case. The [parameter sweep results](corners.csv) were obtained with ngspice 44.2 at its default 27 °C. Set `fit=0` for R28 bypass, `fit=1` for Q3 or `fit=2` for U7. Both gain stages invert. The deck sets GP3 low for an increasing tank amplitude with either gain stage and for a decreasing amplitude with the bypass.

## Bench priorities

Start with U7, C42 = 100 nF and C37 = 330 pF. Watch J4 minus J5 alongside GP1 through both bursts. If testing Q3, compare three C37 values and retest weak replies and quiet gaps after each change.

| Fit | Weakest peak at ±2% | Weakest peak at ±1% | Last loss of idle margin | Pulses at k = 0.05 / 0.10 |
|---|---:|---:|---:|---:|
| Bypass, 330 pF | −12.79 mV | −16.67 mV | 86 µs | 6 / 7 |
| Q3, 330 pF | +13.77 mV | −3.13 mV | 26.07 µs | 6 / 6 |
| Q3, 220 pF | +11.65 mV | −4.04 mV | 20.76 µs | 6 / 8 |
| Q3, 100 pF | +10.22 mV | −4.86 mV | 10.44 µs | 8 / 8 |
| U7, 330 pF | +17.73 mV | −2.12 mV | 20.34 µs | 8 / 8 |

Peaks are the smaller result across both signs at 12 V peak, 847.5 kHz, nominal parts. The idle column gives the latest loss across forced 8–16 V peak tests including sensitivity cases. The bypass misses the full idle margin through the 86 µs window in one case. Pulse counts use zero offset and GP3 low on the gain fits or high on bypass.

- GP3 is modeled as a driven 0 or 3.3 V source through 25 Ω. High gives a stronger idle bias. At 12 V peak and +1% tank change U7 reaches +9.38 mV with GP3 low. At −1% it reaches only −2.12 mV with GP3 high. Both amplifiers also miss the −2% screen at 8 V with 330 pF.
- U7 passes the two stronger coupled cases. Q3 with 220 pF still merges pulses at k = 0.05. With 100 pF at k = 0.10 the quiet gap reaches −3.84 mV, short of −6 mV despite eight ideal pulses. All fits miss the full screen at k = 0.02.
- In forced 8–16 V cases with 330 pF, the Q3 analog supply spans 3.279–3.298 V and U7 spans 3.293–3.312 V. Probe both inputs during TX recovery. In the synthetic 32 V peak stress case, bypass reaches 3.586 V at RD_FAST while 3V3A stays below 3.357 V, despite R28 at 220 Ω. Do not use this stress case as a bench drive target.

## Reading the results

The forced source (`link=0`) produces a 13.56 MHz sine at `pk` volts peak. During the active half of each subcarrier cycle the amplitude changes by the signed fraction `depth`. This fraction describes the tank waveform. It has no conversion to C2 DAC settings. Seven full carrier pauses end at 150 µs. The reply starts at 236 µs with two groups of four switched cycles, each followed by four quiet cycles. The slower rates exercise frequency response only. These bursts do not reproduce complete protocol frames.

The signed signal is RD_FAST minus RD_BASE with GP3 driven high and its negative with GP3 low. Positive means active. The GSV332 model assumes 6 mV hysteresis and up to 3 mV offset. The sweep assumes centered hysteresis and tests three fixed offsets of −3, 0 and +3 mV. `screen=pass` requires all of the following.

- At every offset, an ideal comparator starts idle, produces exactly one completed pulse in response to each of eight active cycles and produces no additional pulses. Each leading edge must land in its own cycle.
- The weakest cycle peak reaches +6 mV and the least-negative return trough reaches −6 mV. Each return window spans 0.5–1.2 cycles after its stimulus begins.
- The input remains at or below −6 mV in the 65–85 µs post-TX window (`residual`) and in the final three cycles of each quiet gap.

`early` covers 20–30 µs after TX. `last_above_neg6_us` measures the last loss of idle margin before the reply, relative to TX end. `idle` is mean RD_FAST and `quiet` is peak signed signal over the final 2 µs before the reply. The rail, detector output (`filt`) and comparator input extrema span 80 µs through the end of the run. `min_width_ns` is the shortest completed ideal pulse across the three offsets. The screen excludes propagation delay, overdrive-dependent pulse loss, input range and rail limits. Inspect those separately.

## Models and limits

- Q3 uses a generic 3904 model. The two sensitivity cases pair forward beta 70 and 300 with +5% and −5% respectively on C34–37 and C41 (`ctr`), and +10% and −10% on the coupling capacitor. U7 uses the same capacitor variations with 8 and 12 MHz gain bandwidth. These joint variations illustrate sensitivity. Component limits, temperature, layout, input leakage and noise require separate evaluation.
- U7 uses a one-pole, slew-limited approximation based on [TI TLV9061 electrical characteristics](https://www.ti.com/lit/ds/symlink/tlv9061.pdf), including typical 10 MHz gain bandwidth and 6.5 V/µs slew at 5 V. Actual behavior at 3.3 V, overload recovery and stability with parasitics need bench checks. The supply model includes R12, reservoir and bypass capacitors, estimated quiescent loads and current returned through D4. It assumes an ideal 3.3 V source upstream of R12. All diodes use generic models.
- With `link>0`, the value is a coupling coefficient. The source uses a differential fundamental with 25.5 Ω on each side, 57 pF tuning and a representative reader winding of 1.785 µH. A hypothetical 1.5 µH, 2 Ω secondary tuned with 91.8 pF switches its parallel load from 3 kΩ to 1 kΩ. Here `pk` is ignored and the sign of `depth` only chooses GP3. Each pair tests the same load at both GP3 settings. The model excludes tag power-up, actual tag impedance, measured 1.0.0 inductance and board geometry. Coupling coefficients cannot establish read distance.
