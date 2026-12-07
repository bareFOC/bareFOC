use barefoc_commander::kinematics::{
    parse_unified_command, CommanderNAxis, KinematicsCommander, UnifiedCommand,
};
use barefoc_core::kinematics::ActuatorAssembly;

use crate::log::rprintln;

use super::board::{clamp_coupling_mask, EmbassyClock, SHARED_DC};
use crate::bsp::{N_MOTORS, N_SENSORS};

pub fn handle_unified_command(
    cmd: &str,
    commander: &mut CommanderNAxis<N_MOTORS, EmbassyClock>,
    assembly: &mut ActuatorAssembly<N_MOTORS, N_SENSORS>,
) {
    match parse_unified_command(cmd, N_MOTORS) {
        UnifiedCommand::Empty => {}
        UnifiedCommand::SelectMotor(mot_idx) => {
            SHARED_DC.lock(|dc| dc.borrow_mut().selected_motor = mot_idx as u8);
            rprintln!("-> Selected Motor {}", mot_idx);
        }
        UnifiedCommand::SetMotorTarget { motor, target } => {
            SHARED_DC.lock(|dc| {
                let mut dc = dc.borrow_mut();
                dc.motors[motor].target = target;
                dc.motors[motor].enabled = true;
            });
            rprintln!("-> Motor {} target set to {} mrad", motor, (target * 1000.0) as i32);
        }
        UnifiedCommand::MotorCommander(raw) => commander.run(raw),
        UnifiedCommand::QueryCouplingMask => {
            rprintln!("-> Current coupling mask: 0x{:02X}", assembly.coupling_mask());
        }
        UnifiedCommand::SetCouplingMask(value) => {
            let mask = clamp_coupling_mask(value);
            assembly.set_coupling_mask(mask);
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.coupling_mask = mask;
                s.kin.coupling_mask = mask;
            });
            commander.kinematics.coupling_mask = mask;
            rprintln!("-> Coupling mask set to 0x{:02X}", mask);
        }
        UnifiedCommand::InvalidCouplingMask(x_arg) => {
            rprintln!("-> Invalid coupling mask '{}' (expected 0..7 or 0x00..0x07)", x_arg);
        }
        UnifiedCommand::SetJointTarget { joint, rad } => {
            assembly.set_joint_target(joint, rad);
            SHARED_DC.lock(|dc| dc.borrow_mut().joint_targets[joint] = rad);
            rprintln!("-> Joint {} target set to {} mrad", joint, (rad * 1000.0) as i32);
        }
        UnifiedCommand::Kinematics(payload) => {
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
        UnifiedCommand::SetSelectedTarget(val) => {
            SHARED_DC.lock(|dc| {
                let mut dc = dc.borrow_mut();
                let sel = (dc.selected_motor as usize).min(N_MOTORS - 1);
                dc.motors[sel].target = val;
                dc.motors[sel].enabled = true;
            });
            rprintln!("-> Target set to {} mrad on selected motor", (val * 1000.0) as i32);
        }
        UnifiedCommand::SetSelectedEnabled(en) => {
            SHARED_DC.lock(|dc| {
                let mut dc = dc.borrow_mut();
                let sel = (dc.selected_motor as usize).min(N_MOTORS - 1);
                dc.motors[sel].enabled = en;
            });
            rprintln!("-> Selected motor enabled: {}", en);
        }
        UnifiedCommand::Status => {
            let dc = SHARED_DC.lock(|s| *s.borrow());
            rprintln!("{} ({}m) mask=0x{:02X}", crate::bsp::BOARD_NAME, N_MOTORS, dc.coupling_mask);
            for i in 0..N_MOTORS {
                let m = &dc.motors[i];
                rprintln!(
                    "m{}: en={} t={} a={} v={} I={}",
                    i,
                    m.enabled,
                    (m.target * 1000.0) as i32,
                    (m.current_angle * 1000.0) as i32,
                    (m.current_velocity * 1000.0) as i32,
                    m.current_ma as i32
                );
            }
        }
        UnifiedCommand::Help => {
            rprintln!("Cmds: A.. [v] | KX <m> | KT <j> <r> | KA <j> | e 1/0 | t <v> | s");
        }
        UnifiedCommand::Unknown(trimmed) => {
            rprintln!("Unknown: '{}'", trimmed);
        }
    }
}