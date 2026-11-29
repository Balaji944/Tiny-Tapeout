<!---
This file is used to generate your project datasheet. Images must be < 512 kb each, < 1 MB combined.
-->

## How it works

A 16-bit **CORDIC** (COordinate Rotation DIgital Computer) engine. CORDIC computes trigonometry using only shifts, adds and a tiny arctan table, so the whole chip is one add/subtract datapath with no multiplier. One micro-rotation is done per clock; 14 iterations give about 11-bit accuracy.

Angles are 16-bit binary angles: `65536 = 360 deg`, `0x4000 = 90 deg`. Amplitude 1.0 is `16384`.

**Modes** (written to the COMMAND register):

| CMD | Mode | Inputs | Result |
|-----|------|--------|--------|
| 1 | ROTATE | angle in `Z` | `X = 16384*cos`, `Y = 16384*sin` |
| 2 | VECTOR | signed `X`, `Y` | `Z = atan2(Y,X)`, `X = 1.6468*sqrt(X^2+Y^2)` (CORDIC gain), `Y ~ 0` |
| 3 | NCO | `FREQ` | free-running sine: 8-bit sample on `uo_out`, 1-bit sigma-delta stream on `uio[7]` |
| 4 | BIST | none | runs ROTATE(45 deg) then VECTOR on the result and compares the exact integer outputs to golden values; `BIST_PASS` goes high on a match |
| 0 | STOP | none | stops NCO, clears DONE / BIST flags |

Keep vector magnitudes below about 19000 so the gained result fits in 16 bits.

**NCO.** A 16-bit phase accumulator advances by `FREQ` once per sample; each sample is a ROTATE (15 clocks). Output frequency is `f_clk/15 * FREQ/65536`. The sine is conditioned to 10 bits, driven (top 8 bits) onto `uo_out`, and also fed to a first-order sigma-delta modulator whose 1-bit stream on `uio[7]` becomes an analog sine through an RC low-pass filter. Measured in the bit-accurate model: about 9.9 effective bits.

**Bus interface.** `ui_in` is the data byte, `uio[3:0]` the register address, `uio[4]` the write strobe (rising edge writes). While not writing, the address also selects which register byte appears on `uo_out`. All inputs pass through 2-flip-flop synchronizers.

| ADDR | Write | Read |
|------|-------|------|
| 0 / 1 | X low / high | X low / high |
| 2 / 3 | Y low / high | Y low / high |
| 4 / 5 | Z low / high (angle) | Z low / high |
| 6 / 7 | FREQ low / high (default 1024) | FREQ low / high |
| 8 | COMMAND (`DATA[2:0]`) | STATUS `{NCO_RUN, BIST_PASS, BIST_DONE, DONE, BUSY}` in bits 4..0 |

**Reliability choices.** One clock, no gated clocks, no latches, every flip-flop reset, all inputs synchronized, slow 25 MHz clock for large timing margin, no multipliers (short wires, low parasitics), and the datapath is idle (no switching) when no command is running. The BIST exploits the fact that CORDIC is fully deterministic: any stuck-at or delay fault in the adders, shifters or arctan table changes the result and fails the signature.

## How to test

1. Reset (`rst_n` low for a few clocks).
2. **Self-test:** write `4` to ADDR 8, then read ADDR 8 until `BIST_DONE` (bit 2) is set. `BIST_PASS` (bit 3, also pin `uio[6]`) must be 1.
3. **Sine/cosine:** write angle low/high bytes to ADDR 4/5 (e.g. `0x2000` = 45 deg), write `1` to ADDR 8, wait for `BUSY` (`uio[5]`) to fall, read X (ADDR 0/1) and Y (ADDR 2/3). Expect about `11585` for both.
4. **atan2 / magnitude:** write X and Y (signed 16-bit) to ADDR 0..3, write `2` to ADDR 8, read Z (angle) and X (magnitude times 1.6468).
5. **Waveform generator:** write `3` to ADDR 8. `uo_out` now shows the live 8-bit sine sample; write `0` to ADDR 8 to stop.

## External hardware

None required. Optional: an RC low-pass filter (about 1 kOhm and 100 nF) on `uio[7]` turns the sigma-delta stream into an analog sine you can see on an oscilloscope, or connect `uo_out[7:0]` to an R-2R resistor ladder for a parallel DAC. The demo board LEDs/switches can be used for the register interface.
