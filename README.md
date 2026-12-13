# MAX30102 heart-rate and SpO2 sensor for Wokwi

A Wokwi custom chip that emulates the MAX30102 pulse oximeter at register level
on I2C (address `0x57`). The SparkFun MAX3010x library, and code that talks to
the registers directly, work unchanged.

The chip makes a synthetic pulse signal (PPG) and writes it into the 32-sample
FIFO, just like the real sensor. Sliders set the heart rate, SpO2, whether a
finger is on the sensor, the strength of the pulse and the die temperature.

## Use it in a Wokwi project

Add the chip to the `dependencies` in your project's `diagram.json`:

```json
"dependencies": {
  "chip-max30102": "github:DarwinWasWrong/wokwi-max30102-chip@1.0.0"
}
```

Then add a part of type `chip-max30102` and wire it to I2C. Add
`SparkFun MAX3010x Pulse and Proximity Sensor Library` in the Library Manager
for the example. A complete example (Arduino Uno: BPM, SpO2 and temperature on
the serial monitor) is in [`example/`](example).

## Pins

| Pin | Use |
| --- | --- |
| VIN, GND | power (not checked) |
| SCL, SDA | I2C, address 0x57 |
| INT | interrupt output, active low (HIGH when idle) |

## Sliders

| Control | Range | Default | Effect |
| --- | --- | --- | --- |
| Heart rate (BPM) | 30–220 | 72 | pulse rate of the signal |
| SpO2 (%) | 70–100 | 98 | sets the red/IR ratio (see below) |
| Finger on sensor | 0 / 1 | 1 | 0 = only a little reflected light (about 1200 counts), no pulse |
| Perfusion index (%) | 0.25–2 | 0.5 | size of the pulse as a % of the IR signal |
| Die temperature (C) | -40–85 | 31 | value read back by a temperature conversion |

Sliders can be moved while the simulation runs.

## The signal

- With a finger, LED current 0x1F (6.2 mA), 411 µs pulse width and the 4096 nA
  range, the IR channel reads about 100000 counts and red about 80000. The
  SparkFun examples treat IR above 50000 as "finger present".
- Counts scale with the LED current (registers 0x0C / 0x0D), pulse width and ADC
  range, and saturate at 262143 (18 bits). At shorter pulse widths the lower bits
  are zero (15–17-bit resolution, left justified as on the real part).
- Each beat has a fast upstroke, a slower fall and a small dicrotic bump. More
  blood means less light, so the counts dip on each beat.
- SpO2 uses the ratio of ratios
  `R = (AC_red / DC_red) / (AC_ir / DC_ir)` and the Maxim reference formula
  `SpO2 = -45.060 R² + 30.354 R + 94.845`. The chip picks R so the formula gives
  the slider value: 98 % gives R ≈ 0.545, 90 % gives R ≈ 0.81.
- The SparkFun `checkForBeat()` function only counts beats when the pulse is
  between about 20 and 1000 counts. At the default perfusion index (0.5 %) the
  IR pulse is about 500 counts. Above about 1 % beat detection may stop working.
  This is how the library behaves, not a chip limit.

## What is emulated

- Modes: heart rate (red only), SpO2 (red + IR), multi-LED (slots 1–4,
  `0x11` / `0x12`). In multi-LED mode, slots after the first empty slot are
  ignored. A slot set to anything other than red or IR (for example the "green"
  slot the SparkFun library enables in its default mode 3) gives 0.
- Sample rate (50–3200 Hz) and sample averaging (1–32) set how fast samples
  arrive in the FIFO, from simulation time.
- FIFO: write, read and overflow pointers, roll-over on or off, almost-full
  level. Reading FIFO_DATA does not advance the register pointer.
- Interrupts: A_FULL, PPG_RDY, PWR_RDY (set at power-up and after reset) and
  DIE_TEMP_RDY. Status registers clear when read, and the INT pin follows.
- Die temperature: writing TEMP_EN starts a 29 ms conversion. The result is in
  0x1F / 0x20 (1/16 °C steps).
- Shutdown (SHDN), soft reset (RESET bit), revision ID 0x03, part ID 0x15.

Not emulated: ambient light cancellation overflow (ALC_OVF), the proximity
function of the MAX30105, and realistic noise (only ±2 counts are added).

## Display

A purple module with the sensor package. The red LED window lights when the
sensor is sampling. A heart icon pulses with each beat, under it are the BPM and
SpO2 slider values, and at the bottom is a scrolling pulse trace. With the
finger slider at 0 the numbers show `--`.

## Example output

```
Part ID 0x15
IR=99848 RED=79933  BPM=25  R=0.545  SpO2=98.0  temp=31.00 C
IR=99864 RED=79940  BPM=71  R=0.546  SpO2=98.0  temp=31.00 C
```

The first BPM is low because the 4-beat average is still filling. The example
skips the first sample the SparkFun library returns, which is always empty.

## Tested

Tested in Wokwi with an Arduino Uno and the SparkFun MAX3010x library:

- Defaults read 71 BPM (72 set) and SpO2 98.0.
- With 120 BPM and SpO2 90 it reads 119 BPM and SpO2 89.6–90.0.
- Finger 0 reads IR 1199 and "no finger?".
- Temperature 36.5 reads 36.50 °C.
- In heart-rate mode with 69 µs pulses, red reads in steps of 8.
- A_FULL at 30 samples pulls INT low after 298 ms (100 Hz) and INT1 reads 0xC0.
- The overflow counter saturates at 31.
- In shutdown no samples are made, and sampling starts again on wake-up.

## Credits

Written by Claude (Anthropic's AI model, using Claude Code), working with
Darwin WasWrong.

## License

MIT
