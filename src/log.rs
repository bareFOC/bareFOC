//! `.cfg`-gated RTT logging facade for the bareFOC firmware runners.
//!
//! `build.rs` emits the `comm_rtt` cfg only when `barefoc.cfg` declares a
//! `[communication ...]` port with `protocol: rtt` (or when the explicit
//! `rtt` cargo feature is enabled). With `comm_rtt`, [`rprintln!`] forwards
//! to `rtt_target::rprintln!` and the `init*` functions open the SEGGER RTT
//! terminal channels. Without it, `rprintln!` compiles to a zero-cost no-op
//! that discards its arguments unevaluated, [`DownChannel`] is a dummy
//! whose `read` always returns 0, and no `rtt-target` / `barefoc-rtt`
//! symbols or ring buffers are linked into the firmware.
//!
//! Upstream reference: SEGGER RTT via the `rtt-target` crate (the
//! `barefoc-rtt` safe wrapper around it). The gating follows the OpenSpec
//! change `cfg-driven-memory-and-rtt` design §2: production boards that do
//! not declare `protocol: rtt` pay no RTT flash or SRAM cost.

/// RTT terminal print macro: forwards to `rtt_target::rprintln!` when
/// `comm_rtt` is active, and is a no-op otherwise.
#[cfg(comm_rtt)]
pub use rtt_target::rprintln;

/// No-op RTT print macro used when `comm_rtt` is inactive. Arguments are
/// discarded unevaluated, so log format strings and their formatting code
/// never reach the firmware image.
#[cfg(not(comm_rtt))]
macro_rules! rprintln {
    ($($tokens:tt)*) => {{}};
}
#[cfg(not(comm_rtt))]
pub(crate) use rprintln;

/// RTT down-channel handle through which host commands arrive.
///
/// With `comm_rtt` this is `rtt_target::DownChannel`; without it, a dummy
/// type whose `read` always returns 0 (runners drain it every tick, and
/// the optimizer folds the dummy drain away).
#[cfg(comm_rtt)]
pub type DownChannel = rtt_target::DownChannel;

/// Dummy down-channel used when `comm_rtt` is inactive.
#[cfg(not(comm_rtt))]
#[derive(Debug)]
pub struct DownChannel;

#[cfg(not(comm_rtt))]
impl DownChannel {
    /// Reads host-command bytes; always 0 (no RTT channel exists).
    pub fn read(&mut self, _buf: &mut [u8]) -> usize {
        0
    }
}

/// Initializes the RTT terminal channels for the FOC supervisor:
/// 4 KiB up channel (`NoBlockSkip`) and 128 B down channel, both named
/// `"Terminal"`, with the up channel selected as the print channel.
///
/// Returns the down channel for host-command draining. Without
/// `comm_rtt`, returns a dummy channel and initializes nothing.
// Only one terminal configuration may be instantiated per firmware image
// (`_SEGGER_RTT` is a single global), so each variant is gated to the
// runner cfg that calls it — exactly as the original call sites were.
#[cfg(all(comm_rtt, has_foc))]
pub fn init() -> DownChannel {
    let channels = rtt_target::rtt_init! {
        up: {
            0: { size: 4096, mode: rtt_target::ChannelMode::NoBlockSkip, name: "Terminal" }
        }
        down: {
            0: { size: 128, name: "Terminal" }
        }
    };
    rtt_target::set_print_channel(channels.up.0);
    channels.down.0
}

/// Initializes the RTT terminal channels for the FOC supervisor:
/// 4 KiB up channel (`NoBlockSkip`) and 128 B down channel, both named
/// `"Terminal"`, with the up channel selected as the print channel.
///
/// Returns the down channel for host-command draining. Without
/// `comm_rtt`, returns a dummy channel and initializes nothing.
#[cfg(all(not(comm_rtt), has_foc))]
pub fn init() -> DownChannel {
    DownChannel
}

/// Initializes the RTT terminal channels for the DC-only supervisor:
/// 2 KiB up channel and 128 B down channel (`NoBlockTrim`), with the up
/// channel selected as the print channel.
///
/// Returns the down channel for host-command draining. Without
/// `comm_rtt`, returns a dummy channel and initializes nothing.
#[cfg(all(comm_rtt, has_dc, not(has_foc)))]
pub fn init_dc() -> DownChannel {
    let channels = rtt_target::rtt_init! {
        up: {
            0: {
                size: 2048,
                mode: rtt_target::ChannelMode::NoBlockTrim,
                name: "Terminal"
            }
        }
        down: {
            0: {
                size: 128,
                mode: rtt_target::ChannelMode::NoBlockTrim,
                name: "Terminal"
            }
        }
    };
    rtt_target::set_print_channel(channels.up.0);
    channels.down.0
}

/// Initializes the RTT terminal channels for the DC-only supervisor:
/// 2 KiB up channel and 128 B down channel (`NoBlockTrim`), with the up
/// channel selected as the print channel.
///
/// Returns the down channel for host-command draining. Without
/// `comm_rtt`, returns a dummy channel and initializes nothing.
#[cfg(all(not(comm_rtt), has_dc, not(has_foc)))]
pub fn init_dc() -> DownChannel {
    DownChannel
}
