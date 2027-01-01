use std::env;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};

fn emit_check_cfg() {
    let cfgs = [
        "mcu_stm32h503cb",
        "mcu_stm32g431cb",
        "mcu_rp2350",
        "mcu_rp2040",
        "mcu_py32f072",
        "mcu_py32f403",
        "mcu_nrf52840",
        "has_bootloader",
        "bus_i3c",
        "bus_i2c",
        "bus_uart",
        "bus_uart_multibus",
        "uart_wire_split",
        "uart_wire_single_hdsel",
        "uart_wire_single_tied",
        "uart_wire_rs485",
        "bus_can",
        "drv_drv8411a",
        "drv_drv8316",
        "drv_drv8311",
        "drv_generic_1pwm",
        "drv_generic_2pwm",
        "drv_generic_3pwm",
        "drv_generic_6pwm",
        "drv_stepper_2pwm",
        "drv_stepper_4pwm",
        "topology_h_bridge",
        "topology_half_bridge",
        "topology_stepper",
        "multi_driver",
        "has_dc",
        "has_bldc_3pwm",
        "has_bldc_6pwm",
        "has_stepper",
        "has_foc",
        "has_i2c_sensors",
        "has_spi_sensors",
        "has_ssi_sensors",
        "has_qei_sensors",
        "sensor_tmag5273",
        "sensor_mt6701",
        "kinematics_2dof",
        "comm_rtt",
        "has_fault_pin",
        "has_sensor_dma",
        "has_two_sensor_buses",
    ];
    for cfg in cfgs {
        println!("cargo:rustc-check-cfg=cfg({cfg})");
    }
}

fn main() {
    emit_check_cfg();

    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR not set"));
    let manifest_dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));

    let board_env = env::var("BAREFOC_BOARD")
        .unwrap_or_else(|_| "examples/microspora/barefoc.cfg".to_string());
    let board_path = if Path::new(&board_env).is_absolute() {
        PathBuf::from(&board_env)
    } else {
        manifest_dir.join(&board_env)
    };

    println!("cargo:rerun-if-env-changed=BAREFOC_BOARD");
    println!("cargo:rerun-if-env-changed=CARGO_FEATURE_BOOTLOADER");
    println!("cargo:rerun-if-env-changed=CARGO_FEATURE_RTT");
    println!("cargo:rerun-if-changed={}", board_path.display());

    let cfg_text = fs::read_to_string(&board_path)
        .unwrap_or_else(|e| panic!("Failed to read BAREFOC_BOARD at {}: {e}", board_path.display()));
    let mut board = bare_bsp::schema::parse_barefoc_cfg(&cfg_text)
        .unwrap_or_else(|e| panic!("Invalid barefoc.cfg at {}: {e}", board_path.display()));

    let bootloader_feature = env::var("CARGO_FEATURE_BOOTLOADER").is_ok();
    if bootloader_feature || board.bootloader.enabled {
        println!("cargo:rustc-cfg=has_bootloader");
    } else {
        // Standalone build without bootloader feature: start app at flash_origin
        board.memory.app_origin = board.memory.flash_origin;
    }

    let memory_x = bare_bsp::codegen::generate_memory_x(&board);
    fs::write(out_dir.join("memory.x"), memory_x).expect("Failed to write memory.x");

    // `parse_barefoc_cfg` above validates named [kinematics <name>] joints and
    // derives KINEMATICS_COUPLING_MASK / KINEMATICS_SENSOR_MAP; generate_bsp_rust_code
    // emits them along with KINEMATICS_JOINTS into bsp_generated.rs.
    let bsp_code = bare_bsp::codegen::generate_bsp_rust_code(&board);
    fs::write(out_dir.join("bsp_generated.rs"), bsp_code)
        .expect("Failed to write bsp_generated.rs");
    let mcu_lower = board.board.mcu.to_ascii_lowercase();
    let is_fpu_mcu = mcu_lower.starts_with("stm32h503")
        || mcu_lower.starts_with("stm32g431")
        || mcu_lower.starts_with("rp2350")
        || mcu_lower.starts_with("nrf52840");
    if board.kinematics_coupling_mask != 0 || (board.total_motor_channels() >= 2 && is_fpu_mcu) {
        println!("cargo:rustc-cfg=kinematics_2dof");
    }

    let defmt_x = out_dir.join("defmt.x");
    if !defmt_x.exists() {
        let _ = File::create(defmt_x).and_then(|mut f| f.write_all(b"SECTIONS { }"));
    }

    // Emit MCU capability cfg
    let mcu = board.board.mcu.to_ascii_lowercase();
    if mcu.starts_with("stm32h503") {
        println!("cargo:rustc-cfg=mcu_stm32h503cb");
    } else if mcu.starts_with("stm32g431") {
        println!("cargo:rustc-cfg=mcu_stm32g431cb");
    } else if mcu.starts_with("rp2350") {
        println!("cargo:rustc-cfg=mcu_rp2350");
    } else if mcu.starts_with("rp2040") {
        println!("cargo:rustc-cfg=mcu_rp2040");
    } else if mcu.starts_with("py32f072") {
        println!("cargo:rustc-cfg=mcu_py32f072");
    } else if mcu.starts_with("py32f403") {
        println!("cargo:rustc-cfg=mcu_py32f403");
    } else if mcu.starts_with("nrf52840") {
        println!("cargo:rustc-cfg=mcu_nrf52840");
    }

    // Emit comm_rtt when any [communication ...] port declares
    // `protocol: rtt` (or the explicit `rtt` cargo feature is on). Without
    // it, runners compile RTT init/logging out entirely (see src/log.rs):
    // no rtt-target ring buffers in SRAM and no log format strings in
    // flash. Pair a `protocol: rtt` cfg with `--features rtt` so the
    // rtt-target/barefoc-rtt/panic-rtt-target crates are linked.
    let cfg_declares_rtt = board
        .communication
        .values()
        .any(|p| p.protocol.eq_ignore_ascii_case("rtt"));
    if cfg_declares_rtt || env::var_os("CARGO_FEATURE_RTT").is_some() {
        println!("cargo:rustc-cfg=comm_rtt");
    }

    // Emit fault-pin / sensor-DMA capability cfgs from the parsed board.
    if board
        .motor_driver
        .values()
        .any(|gd| gd.fault_pin.is_some())
    {
        println!("cargo:rustc-cfg=has_fault_pin");
    }
    if board
        .communication
        .values()
        .any(|p| !p.dma_channels().is_empty() && p.irq.is_some())
    {
        println!("cargo:rustc-cfg=has_sensor_dma");
    }
    if board
        .communication
        .values()
        .filter(|p| !p.dma_channels().is_empty() && p.irq.is_some())
        .count()
        >= 2
    {
        println!("cargo:rustc-cfg=has_two_sensor_buses");
    }

    // Emit primary communication bus capability cfg
    let primary_proto = board
        .primary_host_port()
        .map(|(_, p)| p.protocol.to_ascii_lowercase())
        .unwrap_or_else(|| "uart".to_string());
    match primary_proto.as_str() {
        "i3c" => println!("cargo:rustc-cfg=bus_i3c"),
        "i2c" => println!("cargo:rustc-cfg=bus_i2c"),
        "uart" => println!("cargo:rustc-cfg=bus_uart"),
        "uart-multibus" => {
            println!("cargo:rustc-cfg=bus_uart_multibus");
            println!("cargo:rustc-cfg=uart_wire_split");
        }
        "uart-single-wire" => {
            println!("cargo:rustc-cfg=bus_uart_multibus");
            let has_data = board
                .primary_host_port()
                .and_then(|(_, p)| p.data_pin.as_ref())
                .is_some();
            if has_data {
                println!("cargo:rustc-cfg=uart_wire_single_hdsel");
            } else {
                println!("cargo:rustc-cfg=uart_wire_single_tied");
            }
        }
        "rs485" => {
            println!("cargo:rustc-cfg=bus_uart_multibus");
            println!("cargo:rustc-cfg=uart_wire_rs485");
        }
        "can" | "fdcan" => println!("cargo:rustc-cfg=bus_can"),
        _ => {}
    }

    // Emit motor driver & topology capability cfgs across all [motor_driver] blocks
    if board.motor_driver.len() > 1 {
        println!("cargo:rustc-cfg=multi_driver");
    }
    // Additive per-topology capability flags (task 2.3): unlike the mutually exclusive
    // topology_* flags below, these may be combined on hybrid multi-topology boards.
    let mut has_dc = false;
    let mut has_bldc_3pwm = false;
    let mut has_bldc_6pwm = false;
    let mut has_stepper = false;
    let mut has_h_bridge = false;
    let mut has_half_bridge = false;
    let mut has_stepper_topo = false;
    let mut emitted_cfgs: std::collections::BTreeSet<&'static str> = std::collections::BTreeSet::new();
    for gd in board.motor_driver.values() {
        let drv_type = gd.driver_type.to_ascii_lowercase();
        let cfg_flag = match drv_type.as_str() {
            "drv8411a" => Some("drv_drv8411a"),
            "drv8316" => Some("drv_drv8316"),
            "drv8311" => Some("drv_drv8311"),
            "generic_1pwm" => Some("drv_generic_1pwm"),
            "generic_2pwm" => Some("drv_generic_2pwm"),
            "generic_3pwm" => Some("drv_generic_3pwm"),
            "generic_6pwm" => Some("drv_generic_6pwm"),
            "stepper_2pwm" => Some("drv_stepper_2pwm"),
            "stepper_4pwm" => Some("drv_stepper_4pwm"),
            _ => None,
        };
        if let Some(flag) = cfg_flag {
            if emitted_cfgs.insert(flag) {
                println!("cargo:rustc-cfg={flag}");
            }
        }
        let is_6pwm_half_bridge = gd.topology.eq_ignore_ascii_case("half_bridge")
            && !gd.high_pwm_pin.is_empty();
        match gd.topology.to_ascii_lowercase().as_str() {
            "h_bridge" => {
                has_h_bridge = true;
                has_dc = true;
            }
            "half_bridge" => {
                has_half_bridge = true;
                if is_6pwm_half_bridge {
                    has_bldc_6pwm = true;
                } else {
                    has_bldc_3pwm = true;
                }
            }
            "stepper" => {
                has_stepper_topo = true;
                has_stepper = true;
            }
            _ => {}
        }
    }
    if has_h_bridge {
        println!("cargo:rustc-cfg=topology_h_bridge");
    }
    if has_half_bridge {
        println!("cargo:rustc-cfg=topology_half_bridge");
    }
    if has_stepper_topo {
        println!("cargo:rustc-cfg=topology_stepper");
    }
    if has_dc {
        println!("cargo:rustc-cfg=has_dc");
    }
    if has_bldc_3pwm {
        println!("cargo:rustc-cfg=has_bldc_3pwm");
    }
    if has_bldc_6pwm {
        println!("cargo:rustc-cfg=has_bldc_6pwm");
    }
    if has_stepper {
        println!("cargo:rustc-cfg=has_stepper");
    }
    if has_bldc_3pwm || has_bldc_6pwm || has_stepper {
        println!("cargo:rustc-cfg=has_foc");
    }

    // Emit per-transport sensor capability cfgs from the union of all
    // slots' `supported_mask` (derived per-slot in bare-bsp from the
    // slot's bus protocol / explicit `supported:` / locked `type:`).
    // Drivers whose transport bit is absent are physically unreachable
    // on this PCB and are compiled out of `UniversalSensor` (in
    // barefoc-drivers, via its own build.rs reading the same
    // `BAREFOC_BOARD`; see `sensor.rs` re-export note). SensorType ids
    // below are the canonical `barefoc_registers::SensorType`
    // discriminants (Tmag5273=2, As5600=3, As5048b=4, Mt6701=5,
    // As5047p=6, As5048a=7, Ma730=8, GenericSsi=9, Qei=10, Hall=11).
    // SSI sensors ride an SPI bus, so they also raise `has_spi_sensors`.
    if board.has_i2c_sensors() {
        println!("cargo:rustc-cfg=has_i2c_sensors");
    }
    if board.has_spi_sensors() {
        println!("cargo:rustc-cfg=has_spi_sensors");
    }
    if board.has_ssi_sensors() {
        println!("cargo:rustc-cfg=has_ssi_sensors");
    }
    if board.has_qei_sensors() {
        println!("cargo:rustc-cfg=has_qei_sensors");
    }

    // Emit sensor capability cfg
    let sensor = board
        .primary_sensor()
        .map(|(_, s)| s.active_type().to_ascii_lowercase())
        .unwrap_or_else(|| "virtual".to_string());
    if sensor.starts_with("tmag5273") {
        println!("cargo:rustc-cfg=sensor_tmag5273");
    } else if sensor.starts_with("mt6701") {
        println!("cargo:rustc-cfg=sensor_mt6701");
    }

    println!("cargo:rustc-link-search={}", out_dir.display());
}
