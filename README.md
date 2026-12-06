# bareFOC

Klipper-style `.cfg`-driven, `#![no_std]` Field Oriented Control (FOC) firmware for brushless and gimbal actuators.

Flash once per board using a declarative `barefoc.cfg`, then configure node IDs, kinematics, sensor mapping, and PID gains at runtime over MIPI I3C, CAN, I2C, or UART with non-volatile flash persistence.

---

## Supported Example Boards

| Board | MCU | Gate Driver | Sensor | Host Bus | Config |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **MicroSpora** *(Recommended)* | STM32G431CBU6 | DRV8316 (6-PWM + SPI) | MT6701 (SPI) | FDCAN | [examples/microspora/barefoc.cfg](examples/microspora/barefoc.cfg) |
| **FishyServo** | STM32H503KBU6 | Quad DRV8411A | 4x TMAG5273 (I2C Mux) | MIPI I3C | [examples/fishyservo/barefoc.cfg](examples/fishyservo/barefoc.cfg) |
| **Miniata** | STM32H503KBU6 | DRV8311H (3-PWM) | Dual MT6701 (Shared SPI) | MIPI I3C / UART | [examples/miniata/barefoc.cfg](examples/miniata/barefoc.cfg) |

---

## Prerequisites

Install Rust targets for your MCU:

```bash
# STM32G4 (MicroSpora)
rustup target add thumbv7em-none-eabihf

# STM32H5 (FishyServo, Miniata)
rustup target add thumbv8m.main-none-eabihf
```

Optional tools:
- `probe-rs` (`cargo install probe-rs-tools`) for SWD flashing and RTT logs.
- `arm-none-eabi-objcopy` (or `cargo-binutils`) for generating `.bin` images for BareBoot OTA.

---

## Building Firmware

Select any board configuration with `BAREFOC_BOARD`:

### MicroSpora (`STM32G431`, FDCAN)
```bash
BAREFOC_BOARD=examples/microspora/barefoc.cfg \
  cargo build --release --target thumbv7em-none-eabihf --features stm32g4
```

### FishyServo (`STM32H503`, Native I2C)
```bash
BAREFOC_BOARD=examples/fishyservo/barefoc.cfg \
  cargo build --release --target thumbv8m.main-none-eabihf --features stm32h5
```

### Miniata (`STM32H503`, DRV8311H)
```bash
BAREFOC_BOARD=examples/miniata/barefoc.cfg \
  cargo build --release --target thumbv8m.main-none-eabihf --features stm32h5
```

To generate a raw binary for BareBoot flashing:
```bash
arm-none-eabi-objcopy -O binary \
  target/thumbv8m.main-none-eabihf/release/barefoc \
  firmware.bin
```

---

## Flashing

### Via BareBoot (Handsfree over I3C / I2C / CAN / UART)
```bash
python3 ../bareBoot/host/scripts/flash_app_over_i3c_usb.py \
  --freq 1000 --addr 0x40 firmware.bin
```

### Via SWD (`probe-rs`)
```bash
BAREFOC_BOARD=examples/microspora/barefoc.cfg \
  cargo run --release --target thumbv7em-none-eabihf --features stm32g4
```

---

## Runtime Configuration (Flash Once, Configure as Needed)

After flashing, you do not need to recompile firmware to change:
- **Bus identity**: `NodeId` and joint names
- **Joint coupling**: `CouplingMask` (`0xE3`, u8 R/W, default `0x00`) — `0x01` couples `(0, 1)`, `0x02` couples `(2, 3)`, `0x04` couples `(1, 2)`, `0x08` couples `(0, 2)`, `0x10` couples `(0, 3)`, `0x20` couples `(1, 3)` as `2dof` joints; uncoupled motors run as `1dof`. Write it over MultiBus `0xE3`, Commander `KX <mask>`, Fibre `servo.assembly.config.coupling_mask`, or `set_coupling_mask(u8)` in `barefoc-master`. `0xE2` is reserved.
- **Transmissions**: `linear_gear` (gear ratio, backlash, compliance), `differential` (2x2 `diff_matrix`), `four_bar` / `eccentric_cam` (`linkage_lengths`), or `lut`
- **External sensors**: runtime selection from compiled-in `supported` sensors and `sensor_map`
- **Tuning & limits**: PID gains, LPF time constants, voltage/current/velocity limits

The joint layout itself is declared at build time as named `[kinematics <name>]` blocks in `barefoc.cfg` (`type: 1dof | 2dof`, `motor`/`motors`, `sensor`/`sensors`, `transmission`, `gear_ratio`, `diff_matrix`, `linkage_lengths`, soft limits). `bare-bsp` derives `KINEMATICS_COUPLING_MASK`, `KINEMATICS_SENSOR_MAP`, and `KINEMATICS_JOINTS` from those blocks and seeds them at boot when NVM flash is blank.

Settings can be applied and saved to non-volatile flash using:
- **bareConfig Workbench** (Desktop / WebAssembly GUI)
- **TOML CLI** (`configure_fishyservo_i3c.py --addr 0x40 --config my_joint.toml --save`)

---

## Documentation

- **Configuration Reference**: https://barefoc.github.io/config_reference/
- **Examples**: https://barefoc.github.io/examples/
- **bareConfig Workbench**: https://barefoc.github.io/tools/bareconfig/
- **BareBoot Bootloader**: https://barefoc.github.io/bareboot/
- **Core Library (`barefoc-core`)**: https://github.com/bareFOC/barefoc-core
