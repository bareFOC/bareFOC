#![no_std]
#![no_main]

use core::panic::PanicInfo;
use core::ptr::{read_volatile, write_volatile};
use cortex_m_rt::entry;

// Clocks (STM32H503 reset default: HSIDIV=/2 -> 32 MHz SYSCLK)
const SYSCLK_HZ: u32 = 32_000_000;
const BOOT_BAUD: u32 = 115_200;

// RCC (Non-Secure)
const RCC_BASE: u32 = 0x4402_0C00;
const RCC_AHB2ENR: *mut u32 = (RCC_BASE + 0x08C) as *mut u32;
const RCC_APB2ENR: *mut u32 = (RCC_BASE + 0x0A4) as *mut u32;

// GPIOA (PA0 = Blue LED active-LOW, PA1 = Universal LED active-LOW)
const GPIOA_BASE: u32 = 0x4202_0000;
const GPIOA_MODER: *mut u32 = GPIOA_BASE as *mut u32;
const GPIOA_PUPDR: *mut u32 = (GPIOA_BASE + 0x0C) as *mut u32;
const GPIOA_BSRR: *mut u32 = (GPIOA_BASE + 0x18) as *mut u32;

// GPIOB (PB6 = USART1_TX, AF7, open-drain, pull-up OFF for single-wire HDSEL)
const GPIOB_BASE: u32 = 0x4202_0400;
const GPIOB_MODER: *mut u32 = GPIOB_BASE as *mut u32;
const GPIOB_OTYPER: *mut u32 = (GPIOB_BASE + 0x04) as *mut u32;
const GPIOB_OSPEEDR: *mut u32 = (GPIOB_BASE + 0x08) as *mut u32;
const GPIOB_PUPDR: *mut u32 = (GPIOB_BASE + 0x0C) as *mut u32;
const GPIOB_AFRL: *mut u32 = (GPIOB_BASE + 0x20) as *mut u32;

// USART1 (Non-Secure)
const USART1_BASE: u32 = 0x4001_3800;
const USART_CR1: *mut u32 = USART1_BASE as *mut u32;
const USART_CR2: *mut u32 = (USART1_BASE + 0x04) as *mut u32;
const USART_CR3: *mut u32 = (USART1_BASE + 0x08) as *mut u32;
const USART_BRR: *mut u32 = (USART1_BASE + 0x0C) as *mut u32;
const USART_ISR: *const u32 = (USART1_BASE + 0x1C) as *const u32;
const USART_ICR: *mut u32 = (USART1_BASE + 0x20) as *mut u32;
const USART_RDR: *const u32 = (USART1_BASE + 0x24) as *const u32;
const USART_TDR: *mut u32 = (USART1_BASE + 0x28) as *mut u32;

// IWDG
const IWDG_KR: *mut u32 = 0x4000_3000 as *mut u32;

// SysTick
const SYST_CSR: *mut u32 = 0xE000_E010 as *mut u32;
const SYST_RVR: *mut u32 = 0xE000_E014 as *mut u32;
const SYST_CVR: *mut u32 = 0xE000_E018 as *mut u32;

// SCB AIRCR
const SCB_AIRCR: *mut u32 = 0xE000_ED0C as *mut u32;

// Unique device ID (STM32H503)
const UID_BASE: u32 = 0x08FF_F800;

// Soft-reset mailbox shared with bareBoot
const MAILBOX_ADDR: usize = 0x2000_7FE0;
const REQUEST_BOOTLOADER: u64 = 0x5984_E3FA_6CA1_589B;
const REQUEST_APP: u64 = 0x4649_5348_4150_5031;
const BUS_TYPE_UART_MULTIBUS: u8 = 5;
const DEFAULT_ADDR: u8 = 0x40;

// Multibus envelope constants
const PREAMBLE_0: u8 = 0x55;
const PREAMBLE_1: u8 = 0xA5;
const ADDR_BROADCAST: u8 = 0xFF;
const CH_CONTROL: u8 = 0;
const CH_BAREBOOT: u8 = 1;
const CH_APP: u8 = 2;
const CTRL_DIR: u8 = 0x01;
const OP_DISC_UNMUTE: u8 = 0x01;
const OP_DISC_BRANCH: u8 = 0x02;
const OP_PING: u8 = 0x06;
const OP_BOOTLOADER: u8 = 0xF0;
const NODE_STATE_APP: u8 = 1;
const KATAPULT_UUID_SEED: u64 = 0xA162_31A7;
const MAX_PAYLOAD: usize = 64;

#[inline(always)]
fn iwdg_feed() {
    // SAFETY: IWDG_KR is a write-only hardware reload register.
    unsafe { write_volatile(IWDG_KR, 0xAAAA) };
}

fn system_reset() -> ! {
    cortex_m::interrupt::disable();
    cortex_m::asm::dsb();
    // SAFETY: standard Cortex-M AIRCR SYSRESETREQ sequence.
    unsafe { write_volatile(SCB_AIRCR, 0x05FA_0004) };
    cortex_m::asm::dsb();
    loop {
        cortex_m::asm::nop();
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    system_reset()
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

fn crc16_update(mut crc: u16, byte: u8) -> u16 {
    let mut data = byte ^ (crc & 0xFF) as u8;
    data ^= data << 4;
    crc = (((data as u16) << 8) | (crc >> 8)) ^ ((data as u16) >> 4) ^ ((data as u16) << 3);
    crc
}

fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc = crc16_update(crc, b);
    }
    crc
}

#[inline]
fn fasthash_mix(mut h: u64) -> u64 {
    h ^= h >> 23;
    h = h.wrapping_mul(0x2127_599B_F432_5C37);
    h ^= h >> 47;
    h
}

fn node_uid_from_uid(uid: &[u8; 12]) -> u64 {
    const M: u64 = 0x8803_55F2_1E6D_1965;
    let mut h = KATAPULT_UUID_SEED ^ (12u64).wrapping_mul(M);
    let v0 = u64::from_le_bytes([
        uid[0], uid[1], uid[2], uid[3], uid[4], uid[5], uid[6], uid[7],
    ]);
    h ^= fasthash_mix(v0);
    h = h.wrapping_mul(M);
    let v1 = u64::from_le_bytes([uid[8], uid[9], uid[10], uid[11], 0, 0, 0, 0]);
    h ^= fasthash_mix(v1);
    h = h.wrapping_mul(M);
    fasthash_mix(h)
}

fn read_handoff_addr() -> u8 {
    let mut buf = [0u8; 32];
    // SAFETY: MAILBOX_ADDR is a reserved 32-byte SRAM slot at 0x2000_7FE0.
    unsafe {
        let src = MAILBOX_ADDR as *const u8;
        for (i, b) in buf.iter_mut().enumerate() {
            *b = read_volatile(src.add(i));
        }
    }
    let magic = u64::from_le_bytes([
        buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7],
    ]);
    let crc_stored = u32::from_le_bytes([buf[28], buf[29], buf[30], buf[31]]);
    if magic == REQUEST_APP
        && crc_stored == crc32_ieee(&buf[..28])
        && buf[9] == BUS_TYPE_UART_MULTIBUS
        && (0x01..=0x7F).contains(&buf[8])
    {
        buf[8]
    } else {
        DEFAULT_ADDR
    }
}

fn enter_bootloader(addr: u8) -> ! {
    // Turn off Blue LED before reset
    led_pa0_set(false);
    let mut mb = [0u8; 32];
    mb[0..8].copy_from_slice(&REQUEST_BOOTLOADER.to_le_bytes());
    mb[8] = addr;
    mb[9] = BUS_TYPE_UART_MULTIBUS;
    mb[16..20].copy_from_slice(&BOOT_BAUD.to_le_bytes());
    let crc = crc32_ieee(&mb[..28]);
    mb[28..32].copy_from_slice(&crc.to_le_bytes());
    cortex_m::interrupt::disable();
    // SAFETY: MAILBOX_ADDR is the reserved 32-byte cross-reset SRAM slot.
    unsafe {
        let dst = MAILBOX_ADDR as *mut u8;
        for (i, &b) in mb.iter().enumerate() {
            write_volatile(dst.add(i), b);
        }
    }
    cortex_m::asm::dsb();
    system_reset()
}

fn init_hw() {
    // SAFETY: RCC, GPIOA, GPIOB, USART1, SysTick registers on STM32H503.
    unsafe {
        write_volatile(RCC_AHB2ENR, read_volatile(RCC_AHB2ENR) | 0x03); // GPIOA | GPIOB
        write_volatile(RCC_APB2ENR, read_volatile(RCC_APB2ENR) | (1 << 14)); // USART1EN
        let _ = read_volatile(RCC_APB2ENR);

        // PA0 (Blue LED, active-LOW) = output, drive HIGH (OFF) first
        write_volatile(GPIOA_BSRR, 1 << 0);
        write_volatile(GPIOA_PUPDR, read_volatile(GPIOA_PUPDR) & !0x03);
        write_volatile(GPIOA_MODER, (read_volatile(GPIOA_MODER) & !0x03) | 0x01);

        // PA1 (Universal LED, active-LOW) = output, keep OFF
        write_volatile(GPIOA_BSRR, 1 << 1);
        write_volatile(GPIOA_PUPDR, read_volatile(GPIOA_PUPDR) & !(0x03 << 2));
        write_volatile(GPIOA_MODER, (read_volatile(GPIOA_MODER) & !(0x03 << 2)) | (0x01 << 2));

        // PB6 = AF7, open-drain, medium speed, internal pull-up OFF
        set_pb6_mode(true);

        // USART1 single-wire HDSEL @ 115200 baud
        write_volatile(USART_CR1, 0);
        write_volatile(USART_CR2, 0);
        write_volatile(USART_CR3, 1 << 3); // HDSEL = 1
        write_volatile(USART_BRR, (SYSCLK_HZ / BOOT_BAUD).max(16));
        write_volatile(USART_ICR, 0xFFFF_FFFF);
        write_volatile(USART_CR1, (1 << 0) | (1 << 2) | (1 << 3)); // UE | RE | TE

        // SysTick 1 ms polled tick
        write_volatile(SYST_RVR, (SYSCLK_HZ / 1000) - 1);
        write_volatile(SYST_CVR, 0);
        write_volatile(SYST_CSR, 0x05);
    }
}

fn set_pb6_mode(open_drain: bool) {
    let shift2 = 6 * 2;
    let shift4 = 6 * 4;
    // SAFETY: GPIOB registers for PB6 only.
    unsafe {
        write_volatile(GPIOB_PUPDR, read_volatile(GPIOB_PUPDR) & !(0x03 << shift2));
        write_volatile(
            GPIOB_AFRL,
            (read_volatile(GPIOB_AFRL) & !(0x0F << shift4)) | (7u32 << shift4),
        );
        if open_drain {
            write_volatile(GPIOB_OTYPER, read_volatile(GPIOB_OTYPER) | (1 << 6));
        } else {
            write_volatile(GPIOB_OTYPER, read_volatile(GPIOB_OTYPER) & !(1 << 6));
        }
        write_volatile(
            GPIOB_OSPEEDR,
            (read_volatile(GPIOB_OSPEEDR) & !(0x03 << shift2)) | (0x01 << shift2),
        );
        write_volatile(
            GPIOB_MODER,
            (read_volatile(GPIOB_MODER) & !(0x03 << shift2)) | (0x02 << shift2),
        );
    }
}

#[inline(always)]
fn led_pa0_set(on: bool) {
    // Active-LOW: reset bit (16+0) turns LED ON, set bit (0) turns LED OFF.
    let val = if on { 1u32 << 16 } else { 1u32 << 0 };
    // SAFETY: GPIOA_BSRR is atomic write-only.
    unsafe { write_volatile(GPIOA_BSRR, val) };
}

fn try_read_byte() -> Option<u8> {
    // SAFETY: USART1 ISR/ICR/RDR access.
    unsafe {
        let isr = read_volatile(USART_ISR);
        let errs = isr & 0x0F; // PE | FE | NE | ORE
        if errs != 0 {
            write_volatile(USART_ICR, errs);
        }
        if (isr & (1 << 5)) != 0 {
            iwdg_feed();
            Some((read_volatile(USART_RDR) & 0xFF) as u8)
        } else {
            None
        }
    }
}

fn send_envelope(addr: u8, channel: u8, payload: &[u8], open_drain: bool) {
    let mut frame = [0u8; 6 + MAX_PAYLOAD + 2];
    if payload.len() > MAX_PAYLOAD {
        return;
    }
    let ctrl = ((channel & 0x0F) << 4) | CTRL_DIR;
    frame[0] = PREAMBLE_0;
    frame[1] = PREAMBLE_1;
    frame[2] = addr;
    frame[3] = ctrl;
    let len_le = (payload.len() as u16).to_le_bytes();
    frame[4] = len_le[0];
    frame[5] = len_le[1];
    frame[6..6 + payload.len()].copy_from_slice(payload);
    let crc = crc16_ccitt(&frame[2..6 + payload.len()]);
    let crc_le = crc.to_le_bytes();
    frame[6 + payload.len()] = crc_le[0];
    frame[7 + payload.len()] = crc_le[1];
    let total = 8 + payload.len();

    // SAFETY: single-wire HDSEL TX sequence: mute RE, drive, wait TC, restore OD idle, flush echo, re-enable RE.
    unsafe {
        let cr1 = read_volatile(USART_CR1);
        write_volatile(USART_CR1, cr1 & !(1 << 2)); // RE = 0
        set_pb6_mode(open_drain);
        for &b in &frame[..total] {
            let mut spins = 0u32;
            while (read_volatile(USART_ISR) & (1 << 7)) == 0 && spins < 200_000 {
                spins += 1;
            }
            write_volatile(USART_TDR, b as u32);
            iwdg_feed();
        }
        let mut spins = 0u32;
        while (read_volatile(USART_ISR) & (1 << 6)) == 0 && spins < 500_000 {
            iwdg_feed();
            spins += 1;
        }
        set_pb6_mode(true); // Always restore AF7 open-drain idle, pull-up OFF
        let mut drain = 0u32;
        while (read_volatile(USART_ISR) & (1 << 5)) != 0 && drain < 64 {
            let _ = read_volatile(USART_RDR);
            drain += 1;
        }
        let errs = read_volatile(USART_ISR) & 0x0F;
        if errs != 0 {
            write_volatile(USART_ICR, errs);
        }
        write_volatile(USART_CR1, cr1 | (1 << 2)); // RE = 1
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum RxState {
    Hunt,
    Sync,
    Header,
    Payload,
    Skip,
    CrcLo,
    CrcHi,
}

struct Parser {
    own_addr: u8,
    state: RxState,
    addr: u8,
    ctrl: u8,
    len_lo: u8,
    hdr_pos: u8,
    buffered: bool,
    plen: usize,
    ppos: usize,
    payload: [u8; MAX_PAYLOAD],
    crc: u16,
    crc_lo: u8,
    skip_rem: usize,
    idle_ms: u32,
}

impl Parser {
    fn new(own_addr: u8) -> Self {
        Self {
            own_addr,
            state: RxState::Hunt,
            addr: 0,
            ctrl: 0,
            len_lo: 0,
            hdr_pos: 0,
            buffered: false,
            plen: 0,
            ppos: 0,
            payload: [0; MAX_PAYLOAD],
            crc: 0xFFFF,
            crc_lo: 0,
            skip_rem: 0,
            idle_ms: 0,
        }
    }

    fn reset(&mut self) {
        self.state = RxState::Hunt;
        self.hdr_pos = 0;
        self.ppos = 0;
        self.skip_rem = 0;
        self.idle_ms = 0;
    }

    fn tick_1ms(&mut self) {
        self.idle_ms = self.idle_ms.saturating_add(1);
        if self.idle_ms >= 50 && self.state != RxState::Hunt {
            self.reset();
        }
    }

    fn feed(&mut self, byte: u8) -> bool {
        self.idle_ms = 0;
        match self.state {
            RxState::Hunt => {
                if byte == PREAMBLE_0 {
                    self.state = RxState::Sync;
                }
                false
            }
            RxState::Sync => {
                if byte == PREAMBLE_1 {
                    self.state = RxState::Header;
                    self.hdr_pos = 0;
                    self.crc = 0xFFFF;
                } else if byte != PREAMBLE_0 {
                    self.state = RxState::Hunt;
                }
                false
            }
            RxState::Header => {
                match self.hdr_pos {
                    0 => {
                        self.addr = byte;
                        self.buffered = byte == self.own_addr || byte == ADDR_BROADCAST;
                        if self.buffered {
                            self.crc = crc16_update(self.crc, byte);
                        }
                        self.hdr_pos = 1;
                    }
                    1 => {
                        self.ctrl = byte;
                        if self.buffered {
                            self.crc = crc16_update(self.crc, byte);
                        }
                        self.hdr_pos = 2;
                    }
                    2 => {
                        self.len_lo = byte;
                        if self.buffered {
                            self.crc = crc16_update(self.crc, byte);
                        }
                        self.hdr_pos = 3;
                    }
                    _ => {
                        let len = u16::from_le_bytes([self.len_lo, byte]) as usize;
                        self.plen = len;
                        if self.buffered {
                            self.crc = crc16_update(self.crc, byte);
                            if len > MAX_PAYLOAD {
                                self.skip_rem = len + 2;
                                self.state = RxState::Skip;
                                return false;
                            }
                            self.ppos = 0;
                            self.state = if len == 0 {
                                RxState::CrcLo
                            } else {
                                RxState::Payload
                            };
                        } else {
                            self.skip_rem = len + 2;
                            self.state = RxState::Skip;
                        }
                    }
                }
                false
            }
            RxState::Payload => {
                self.payload[self.ppos] = byte;
                self.ppos += 1;
                self.crc = crc16_update(self.crc, byte);
                if self.ppos >= self.plen {
                    self.state = RxState::CrcLo;
                }
                false
            }
            RxState::Skip => {
                self.skip_rem = self.skip_rem.saturating_sub(1);
                if self.skip_rem == 0 {
                    self.state = RxState::Hunt;
                }
                false
            }
            RxState::CrcLo => {
                self.crc_lo = byte;
                self.state = RxState::CrcHi;
                false
            }
            RxState::CrcHi => {
                let rx_crc = u16::from_le_bytes([self.crc_lo, byte]);
                self.state = RxState::Hunt;
                rx_crc == self.crc
            }
        }
    }
}

fn read_u64_le(data: &[u8], off: usize) -> u64 {
    u64::from_le_bytes([
        data[off],
        data[off + 1],
        data[off + 2],
        data[off + 3],
        data[off + 4],
        data[off + 5],
        data[off + 6],
        data[off + 7],
    ])
}

#[entry]
fn main() -> ! {
    init_hw();
    let own_addr = read_handoff_addr();
    let mut uid = [0u8; 12];
    // SAFETY: STM32H503 factory UID is read-only flash at UID_BASE.
    unsafe {
        for i in 0..3 {
            let w = read_volatile((UID_BASE + i as u32 * 4) as *const u32);
            uid[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
    }
    let node_uid = node_uid_from_uid(&uid);

    let mut parser = Parser::new(own_addr);
    let mut muted = false;
    let mut ms: u32 = 0;

    loop {
        iwdg_feed();

        // Poll 1 ms SysTick COUNTFLAG for double-pulse heartbeat on PA0 (active-LOW):
        // 0..80 ON, 80..200 OFF, 200..280 ON, 280..1000 OFF
        if unsafe { (read_volatile(SYST_CSR) & (1 << 16)) != 0 } {
            ms = (ms + 1) % 1000;
            let led_on = ms < 80 || (200..280).contains(&ms);
            led_pa0_set(led_on);
            parser.tick_1ms();
        }

        // Poll single-wire USART1 RX
        while let Some(b) = try_read_byte() {
            if parser.feed(b) {
                let ch = parser.ctrl >> 4;
                let plen = parser.plen;
                let p = &parser.payload[..plen];

                match ch {
                    CH_CONTROL if plen >= 1 => match p[0] {
                        OP_DISC_UNMUTE => {
                            let mode = if plen >= 2 { p[1] } else { 0 };
                            if mode == 1 {
                                muted = false;
                            }
                        }
                        OP_DISC_BRANCH if plen >= 17 && !muted => {
                            let lo = read_u64_le(p, 1);
                            let hi = read_u64_le(p, 9);
                            if node_uid >= lo && node_uid <= hi {
                                let mut reply = [0u8; 10];
                                reply[0] = OP_DISC_BRANCH;
                                reply[1..9].copy_from_slice(&node_uid.to_le_bytes());
                                reply[9] = NODE_STATE_APP;
                                send_envelope(own_addr, CH_CONTROL, &reply, true);
                            }
                        }
                        OP_PING => {
                            let mut reply = [0u8; 11];
                            reply[0] = OP_PING;
                            reply[1..9].copy_from_slice(&node_uid.to_le_bytes());
                            reply[9] = NODE_STATE_APP;
                            reply[10] = own_addr;
                            send_envelope(own_addr, CH_CONTROL, &reply, false);
                        }
                        OP_BOOTLOADER => {
                            let reply = [OP_BOOTLOADER, 0x00];
                            send_envelope(own_addr, CH_CONTROL, &reply, false);
                            enter_bootloader(own_addr);
                        }
                        _ => {}
                    },
                    CH_BAREBOOT if parser.addr == own_addr => {
                        // Any Katapult command addressed to this node requests bootloader entry.
                        enter_bootloader(own_addr);
                    }
                    CH_APP if parser.addr == own_addr => {
                        // Accept either single-byte 0xF0 strobe or reg 0x0063=0xF0 write.
                        let is_f0 = (plen == 1 && p[0] == OP_BOOTLOADER)
                            || (plen >= 4 && p[0] == 0x63 && p[1] == 0x00 && p[plen - 1] == OP_BOOTLOADER);
                        if is_f0 {
                            let reply = [OP_BOOTLOADER, 0x00];
                            send_envelope(own_addr, CH_APP, &reply, false);
                            enter_bootloader(own_addr);
                        }
                    }
                    _ => {}
                }
            }
        }
    }
}
