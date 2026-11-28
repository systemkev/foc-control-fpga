# FPGA Field-Oriented Motor Control

This is a VHDL implementation of a three-phase field-oriented motor controller. It is built around a 100 MHz FPGA clock, an AS5048A magnetic encoder, two XADC current-sense channels, and a SimpleFOC Shield three-phase driver.

The main integration point is `motor_controller_top` in `blocks/sequencer/top_foc_sequencer.vhd`. The default constants set a 20 kHz PWM rate, a 12 V bus, and a 7-pole-pair motor. Those are source-level defaults in `blocks/packages/common_pkg.vhd`, not universal hardware settings. Feel free to change for your motor!

## Architecture
The controller runs as a cascade:

- The position loop produces a velocity target.
- The velocity loop produces a q-axis current target, with d-axis current held at zero.
- The current loop regulates d/q current and produces d/q voltage commands.
- Inverse transforms and SVPWM turn those commands into three PWM duties.

Current mode bypasses the outer loops and accepts direct d/q current targets. The current target is still clamped by the configured current limit.

The sequencer treats a PWM period as the basic control transaction. It starts an encoder read each period, samples phase current near the center of the PWM cycle, and only starts the FOC transform path after both a current sample and the corresponding sine/cosine result are available. This keeps the current and electrical-angle data from drifting into different PWM periods.

## Control timing

With the default 100 MHz clock and 20 kHz PWM setting:

| Loop | Nominal rate | Notes |
| --- | ---: | --- |
| Current | 20 kHz | Runs once per valid, aligned current and angle sample. |
| Velocity | 4 kHz | PI controller that generates q-axis current. |
| Position | 1 kHz | Proportional controller that generates a velocity target. |

The AS5048A interface runs at 5 MHz SPI. The position tracker unwraps the encoder count across mechanical turns and applies a small IIR filter to the velocity estimate. Electrical angle is then formed from mechanical angle, pole-pair count, and an electrical offset before being sent to the CORDIC block.

The active CORDIC implementation is iterative and uses 20 rotations. A separate fully pipelined CORDIC implementation is included in the repository but is not instantiated by the top level.

## Operating modes

`CONTROL[2:1]` selects the operating mode:

| Value | Mode | Target source |
| --- | --- | --- |
| `00` | Current | `TARGET_DQ` supplies Id and Iq directly. |
| `01` | Velocity | `TARGET_VEL` feeds the velocity PI loop. |
| `10` | Position | `TARGET_POS` feeds the position loop, then the velocity loop. |
| `11` | Disabled | Motor drive remains off. |

`CONTROL[0]` is the enable bit. The drive only turns on once enable is set, a valid mode is selected, encoder and current data have both arrived, calibration is done, and no sensor fault is latched.

Other control bits are:

- Bit 3: write-one current-offset calibration request
- Bit 4: write-one sensor fault clear request
- Bit 5: manual electrical-angle mode
- Bit 6: encoder direction inversion
- Bit 7: defined in the register package but not consumed by the current top level

`MANUAL_ELEC[13:0]` has two uses. In normal operation it is the electrical encoder offset. With manual electrical-angle mode enabled, it becomes the absolute test angle used by the CORDIC path.

## Current sensing and safety behavior

The current reader uses VAUX4 and VAUX6 for phase A and B. Phase C is reconstructed as `-(A + B)`. On reset, and whenever calibration is requested, it averages 256 current samples to calculate the A and B offsets. Motor enable stays low while calibration is active.

The top level also has a sensor-presence watchdog. If either encoder data or current data stops arriving for three PWM periods, it latches a fault and disables the motor. Clearing the fault does not override an input that is still missing.

PWM outputs are centered and updated at the boundary of a PWM period. The FPGA wrapper does not add dead time since the external driver I used (L6234D) adds its own dead time. If your driver does not add its own dead time, consider adding some dead time in the RTL to prevent shorts.

## UART register interface

The host link is 921600 baud, 8N1. Requests and read responses are eight bytes long:

```text
Request:  AA | command | address | data[31:24] | data[23:16] | data[15:8] | data[7:0] | CRC
Response: AA | 00      | address | data[31:24] | data[23:16] | data[15:8] | data[7:0] | CRC
```

`01` is a read command and `02` is a write command. A read request still includes four data bytes, which can be zero. Writes do not generate a response. The CRC is CRC-8 with polynomial `0x07`, initial value `0x00`, processed MSB first over the first seven bytes.

| Address | Register group |
| --- | --- |
| `0x00` to `0x03` | Current PI gains, integrator limit, and voltage limit |
| `0x04` to `0x07` | Velocity PI gains, integrator limit, and current limit |
| `0x08` to `0x0A` | Position gain, velocity limit, and deadband |
| `0x0B` | Control |
| `0x0C` to `0x0F` | D/Q target, velocity target, position target, and manual electrical angle/offset |
| `0x10` to `0x17` | Status, position, velocity, current, electrical-angle, and calibration telemetry |

All control values are fixed point. The main data formats are:

| Signal | Format |
| --- | --- |
| Phase current | signed Q3.12 |
| Phase voltage | signed Q5.12 |
| Mechanical velocity | signed Q8.20 |
| Sine and cosine | signed Q1.14 |

Gain and limit registers use different formats for each loop. Their exact formats are documented on the corresponding VHDL entity ports. UART values are raw fixed-point bit patterns, not floating-point numbers.

## Source layout

| Path | Contents |
| --- | --- |
| `blocks/sequencer/` | Top-level integration, scheduling, safety gating, and telemetry packing |
| `blocks/adc/` | XADC current acquisition, calibration, scaling, and phase-C reconstruction |
| `blocks/spi/` | AS5048A SPI master with parity checking and error-flag clearing |
| `blocks/kinematics/` | Multi-turn position tracking, filtered velocity, and mechanical-to-electrical conversion |
| `blocks/cordic/` | Iterative and pipelined sine/cosine generators |
| `blocks/transforms/` | Clarke, Park, inverse Park, and inverse Clarke transforms |
| `blocks/foc/` | Position, velocity, and current control loops |
| `blocks/sv_pwm/` | Zero-sequence SVPWM, centered PWM generation, and output gating |
| `blocks/uart/` and `blocks/reg_file/` | UART framing, register parsing, readback, and control storage |
| `blocks/packages/` | Fixed-point types, constants, register addresses, and protocol definitions |
| `common/` | Reusable synchronizer and asynchronous FIFO blocks |
| `sim/` | SystemVerilog testbenches for transforms, CORDIC, PWM, UART, SPI, sensor handling, FOC datapath, and top-level behavior |

## Building and simulation

To target hardware, provide:
1. A compatible Xilinx `xadc_wiz_0` IP block with the VAUX4 and VAUX6 connections used by `motor_current_reader`.
2. Board constraints (an XDC file) for the clock, UART, encoder SPI, XADC pins, PWM outputs, and motor-enable pin.
3. Settings in `common_pkg.vhd` that match the clock, bus voltage, PWM frequency, and motor pole count of your motor.

Compile the package files before the modules that use them, then compile the common blocks, functional blocks, and finally `blocks/sequencer/top_foc_sequencer.vhd`. The simulation directory contains focused testbenches as well as broader scoreboards for the UART and FOC paths. The XADC-dependent integration testbenches include behavioral replacements for the generated XADC IP.

Before applying motor power, verify current-sense scaling and polarity, encoder direction, electrical offset, driver enable behavior, and all configured limits on the actual hardware.
