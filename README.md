# Synchronous Boost Converter: 5 V → 12 V, 24 W, 100 kHz

A closed-loop synchronous boost converter built on perfboard. It is driven by an STM32F303RE (Nucleo) through an IR2110 high/low-side driver with two IRFZ44N MOSFETs. A personal project I built after graduation to deepen my power electronics skills.

**Full technical report:** [PDF](01_Report/Synchronous_Boost_Converter_Report.pdf) · [DOCX](01_Report/Synchronous_Boost_Converter_Report.docx)  
*Türkçe: [BENIOKU.md](BENIOKU.md) · [Rapor (PDF)](01_Report/Turkish/Senkron_Boost_Rapor_TR.pdf)*

<p align="center">
  <img src="06_Photos/photo_3_board_top.jpg" width="32%">
  <img src="05_Measurements/Scope_PNG/06_SW_and_HO_running.png" width="42%">
</p>

## Results

| | Design / simulation | Prototype |
|---|---|---|
| Switching frequency | 100 kHz | 99.8 kHz |
| Dead time | 156 ns (set) | 182 ns (at driver output) |
| Output voltage | 12.0 V | 12.0 V, regulated under load |
| Duty cycle | 0.583 (lossless) | 0.613 |
| Efficiency | 95.5 % at 24 W (PLECS) | 86 ± 2 % at 13.6 W (perfboard) |

The efficiency gap is mostly the perfboard itself. The duty-cycle shift points to about 0.12 Ω of series resistance, and only about 50 mΩ of that comes from the inductor, shunt and MOSFET. The rest is wire traces, solder joints and terminal blocks. A PCB with short, wide copper should land much closer to the simulated value.

## Hardware

- **Power stage:** 2 × IRFZ44N (55 V, 17.5 mΩ), each on its own heatsink. The TO-220 tabs sit at different potentials (SW node and 12 V).
- **Inductor:** hand-wound, 28 turns of 1.2 mm wire on a T80-26 iron-powder toroid. Measured at 36.1 µH (no load) from an LC resonance test with a 100 nF film capacitor.
- **Driver:** IR2110 at 12 V, with a 1N5819 + 1 µF bootstrap. The high-side gate rises to ~23 V relative to ground.
- **Output caps:** 2 × 470 µF low-ESR electrolytic plus 3 × 1 µF film capacitors placed close to the MOSFETs.
- **Dead-time diode:** an SS34 Schottky across Q2 carries the inductor current during the dead time instead of the body diode.
- **Sensing:**
  - Output voltage through a 56 k / 10 k divider.
  - Inductor current through a 10 mΩ shunt with a Kelvin connection, amplified ×16 by the STM32's internal OPAMP2 in PGA mode (0.16 V/A).
- **Grounds:** separate signal and power grounds, joined only through the shunt.

<p align="center">
  <img src="04_Schematic_and_Layout/schematic.png" width="80%">
</p>

## Firmware

STM32Cube HAL in C, built with PlatformIO. Developed in three stages:

| Project | What it does |
|---|---|
| [`ir2110_test_pio`](03_Firmware/ir2110_test_pio) | 100 kHz complementary PWM, duty set from the user button. Driver test. |
| [`boost_v2_pio`](03_Firmware/boost_v2_pio) | Open loop, with ADC + OPAMP measurement and serial output. |
| [`boost_v3_pio`](03_Firmware/boost_v3_pio) | **Final version.** Closed-loop PI with soft start, input detection, current limit, OVP and OCP. |

- **PWM:** TIM1 CH1/CH1N complementary outputs at 64 MHz / 640 = 100 kHz. Hardware dead time is 10 ticks (156 ns).
- **Control loop (1 kHz):**
  1. Measure voltage and current, 32-sample average.
  2. Trip OVP (14 V) or OCP (8 A) and latch the fault.
  3. Ramp the reference during soft start (0.8 s).
  4. Run the PI controller (Kp = 0.001, Ki = 2), with crossover kept around 10 Hz, well below the LC resonance.
  5. Cut duty proportionally above 6 A (current limit).
  6. Clamp duty to 0.05–0.70.
- **Input detection:** with PWM off, the firmware watches the voltage that appears at the output through the diodes across Q2. It starts soft start only after the input has been present for 200 ms. Without this, the integrator wound up to maximum duty before power arrived, and a cold lamp load tripped OCP.
- **Telemetry:** Vout, IL, duty and estimated input power over USART2 at 115200 baud. The LED blink pattern shows the current state.

## Simulation

- **PLECS:** loss-aware models (R<sub>DS(on)</sub>, inductor DCR, source resistance, ESR) for open loop, closed loop and load step.
- **LTspice:** a cross-check using the manufacturer's IRFZ44N model.

| Simulation | Output | Inductor current | Efficiency |
|---|---|---|---|
| PLECS closed loop | 12.0 V | | 95.5 % |
| LTspice, ideal caps | 11.54 V | 4.69 A | 96.5 % |
| LTspice, with ESR | | | 95.9 % |

<p align="center">
  <img src="02_Simulation/Plots/sim_05_closed_loop_vout.png" width="45%">
  <img src="02_Simulation/Plots/sim_08_load_step_vout.png" width="45%">
</p>

## Measurements

Captured on a FNIRSI DPOX180H. Original BMP and waveform files are in [`05_Measurements/Scope_Original`](05_Measurements/Scope_Original).

| | |
|---|---|
| ![](05_Measurements/Scope_PNG/02_STM32_PA8_PB13_PWM.png) STM32 complementary PWM, 99.8 kHz | ![](05_Measurements/Scope_PNG/05_IR2110_dead_time_182ns.png) Dead time at driver output, 182 ns |
| ![](05_Measurements/Scope_PNG/06_SW_and_HO_running.png) SW node and high-side gate in operation | ![](05_Measurements/Scope_PNG/07_inductor_current_PA6_and_SW.png) Inductor current (CCM) and SW node |

## What went wrong, and what I learned

- **Clock:** the F303's HSI feeds the PLL through a configurable prescaler. Leaving it unset ran the core at 128 MHz, and it was unstable until the prescaler was set to 2.
- **Inductor:** the first coil had damaged enamel and shorted turns. It showed no ringing at all in the LC test.
- **Voltage reading error:** the divider's bottom resistor was on power ground while the ADC measured against signal ground. The 45 mV difference between them was multiplied ×6.6, so the ADC read 12.0 V while the meter showed 11.7 V.
- **Current reading error:** the Kelvin wire was soldered to the power-ground trace instead of the shunt pad, so the trace's voltage drop was added to the reading (48 mV vs 30.9 mV).
- **Inductor saturation:** at about 3 A the inductance dropped to about 17 µH, roughly half of the no-load value. As a result, the current ripple was 1.85 A instead of the designed 1.2 A.

## Next version

1. Move to a PCB with a tight Q1–Q2–film-cap loop and wide copper.
2. Use a larger core or a material that holds its inductance better under DC bias (e.g. -52).
3. Tie the divider's bottom end and the MCU ground to the signal-ground pad of the shunt, and the Kelvin wire to its other pad, to remove the measurement errors under load.
4. Sample the ADC in sync with the PWM and run the loop in an interrupt at a higher rate, as a base for average current-mode control.
5. Test at full load (24 W) with a supply that can deliver at least 6 A, and measure efficiency at several load points.

## Repository layout

```
01_Report/                 technical report (.pdf, .docx); Turkish original in Turkish/
02_Simulation/             PLECS models, LTspice schematic, plots
03_Firmware/               PlatformIO projects (STM32Cube HAL)
04_Schematic_and_Layout/   schematic, perfboard layout, interactive 3D view (board_3d.html)
05_Measurements/           oscilloscope captures: named PNGs + original BMP/waveform files
06_Photos/                 photos of the build
```

## Acknowledgements

I used Claude (Anthropic) as an AI assistant for writing and translating the report and for setting up the simulation models. The design calculations, firmware, hardware build and measurements are my own.

## License

MIT. See [LICENSE](LICENSE).

Musa Çetiner · [musacetiner262@gmail.com](mailto:musacetiner262@gmail.com)
