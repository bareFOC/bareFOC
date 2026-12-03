use barefoc_commander::kinematics::{CommanderNAxis, KinematicsCommander};
use barefoc_core::kinematics::ActuatorAssembly;
use rtt_target::rprintln;

use super::state::{clamp_coupling_mask, parse_coupling_mask_arg, EmbassyClock, SHARED_DC};
use crate::bsp::{N_MOTORS, N_SENSORS};

pub fn handle_unified_command(
    cmd: &str,
    commander: &mut CommanderNAxis<N_MOTORS, EmbassyClock>,
    assembly: &mut ActuatorAssembly<N_MOTORS, N_SENSORS>,
) {
    let trimmed = cmd.trim();
    if trimmed.is_empty() {
        return;
    }

    let first = trimmed.chars().next().unwrap_or(' ');
    let upper = first.to_ascii_uppercase();
    if upper.is_ascii_uppercase() && upper != 'K' {
        let mot_idx = (upper as u8 - b'A') as usize;
        if mot_idx < N_MOTORS {
            let payload = trimmed[1..].trim_start();
            if payload.is_empty() {
                SHARED_DC.lock(|dc| dc.borrow_mut().selected_motor = mot_idx as u8);
                rprintln!("-> Selected Motor {} ('{}')", mot_idx, upper);
            } else if let Ok(val) = barefoc_commander::parse_f32(payload) {
                SHARED_DC.lock(|dc| {
                    let mut dc = dc.borrow_mut();
                    dc.motors[mot_idx].target = val;
                    dc.motors[mot_idx].enabled = true;
                });
                rprintln!("-> Motor {} target set to {} mrad", mot_idx, (val * 1000.0) as i32);
            } else {
                commander.run(trimmed);
            }
            return;
        }
    }

    match first {
        'K' | 'k' => {
            let payload = trimmed[1..].trim_start();
            if payload.starts_with('X') || payload.starts_with('x') {
                let x_arg = payload[1..].trim_start();
                if x_arg.is_empty() {
                    rprintln!("-> Current coupling mask: 0x{:02X}", assembly.coupling_mask());
                } else if let Some(value) = parse_coupling_mask_arg(x_arg) {
                    let mask = clamp_coupling_mask(value);
                    assembly.set_coupling_mask(mask);
                    SHARED_DC.lock(|dc| {
                        let mut s = dc.borrow_mut();
                        s.coupling_mask = mask;
                        s.kin.coupling_mask = mask;
                    });
                    commander.kinematics.coupling_mask = mask;
                    rprintln!("-> Coupling mask set to 0x{:02X}", mask);
                } else {
                    rprintln!("-> Invalid coupling mask '{x_arg}' (expected 0..7 or 0x00..0x07)");
                }
            } else if payload.starts_with('T') || payload.starts_with('t') {
                let parts: heapless::Vec<&str, 4> = payload[1..].split_whitespace().collect();
                if parts.len() >= 2 {
                    if let (Ok(j), Ok(rad)) = (
                        parts[0].parse::<usize>(),
                        barefoc_commander::parse_f32(parts[1]),
                    ) {
                        if j < N_MOTORS {
                            assembly.set_joint_target(j, rad);
                            SHARED_DC.lock(|dc| {
                                dc.borrow_mut().joint_targets[j] = rad;
                            });
                            rprintln!("-> Joint {} target set to {} mrad", j, (rad * 1000.0) as i32);
                        }
                    }
                }
            } else {
                if KinematicsCommander::handle(&mut commander.kinematics, payload).is_ok()
                    && (payload.starts_with('C') || payload.starts_with('c'))
                {
                    let cmd = commander.kinematics.calib_cmd;
                    SHARED_DC.lock(|dc| {
                        let mut s = dc.borrow_mut();
                        let sel = (s.selected_motor as usize).min(N_MOTORS - 1);
                        s.motors[sel].calib_cmd = cmd;
                    });
                }
            }
        }
        't' => {
            let parts: heapless::Vec<&str, 4> = trimmed.split_whitespace().collect();
            if parts.len() > 1 {
                if let Ok(val) = barefoc_commander::parse_f32(parts[1]) {
                    SHARED_DC.lock(|dc| {
                        let mut dc = dc.borrow_mut();
                        let sel = (dc.selected_motor as usize).min(N_MOTORS - 1);
                        dc.motors[sel].target = val;
                        dc.motors[sel].enabled = true;
                    });
                    rprintln!("-> Target set to {} mrad on selected motor", (val * 1000.0) as i32);
                }
            }
        }
        'e' => {
            let parts: heapless::Vec<&str, 4> = trimmed.split_whitespace().collect();
            let en = if parts.len() > 1 {
                parts[1] == "1" || parts[1] == "on"
            } else {
                true
            };
            SHARED_DC.lock(|dc| {
                let mut dc = dc.borrow_mut();
                let sel = (dc.selected_motor as usize).min(N_MOTORS - 1);
                dc.motors[sel].enabled = en;
            });
            rprintln!("-> Selected motor enabled: {}", en);
        }
        's' => {
            let dc = SHARED_DC.lock(|s| *s.borrow());
            rprintln!("=== {} ({}-AXIS DC) STATUS ===", crate::bsp::BOARD_NAME, N_MOTORS);
            rprintln!("  Coupling Mask: 0x{:02X}", dc.coupling_mask);
            rprintln!("  Sensor Map: {:?}", dc.sensor_map);
            for (idx, name) in dc.joint_names.iter().enumerate() {
                if !name.is_empty() {
                    rprintln!("  Joint {}: {}", idx, name);
                }
            }
            for i in 0..N_MOTORS {
                let m = &dc.motors[i];
                rprintln!(
                    "  Motor {}: en={}, tgt={} mrad, ang={} mrad, vel={} mrad/s, I={} mA",
                    i,
                    m.enabled,
                    (m.target * 1000.0) as i32,
                    (m.current_angle * 1000.0) as i32,
                    (m.current_velocity * 1000.0) as i32,
                    m.current_ma as i32
                );
            }
        }
        'h' | '?' => {
            rprintln!("Available Commands:");
            rprintln!("  A.. [val]      - Select motor or set target (e.g. 'A 1.57')");
            rprintln!("  KX <mask>      - Set 2-DOF coupling mask (bit0=(0,1), bit1=(2,3), bit2=(1,2))");
            rprintln!("  KT <j> <rad>   - Set joint target position");
            rprintln!("  KA <j>         - Query joint angle");
            rprintln!("  e 1 / 0        - Enable / Disable selected motor");
            rprintln!("  t <val>        - Set target on selected motor");
            rprintln!("  s              - Print {}-axis joint / coupling status", N_MOTORS);
        }
        _ => {
            rprintln!("Unknown command: '{}'. Type 'h' for help.", trimmed);
        }
    }
}
