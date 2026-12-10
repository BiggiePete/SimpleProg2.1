//! ssp21_rfw — CMSIS-DAP v2 firmware for the Super Simple Prog SSP2.1 board.
//!
//! Runs entirely on the STM32F103C8T6 with no bootloader:
//!
//! * **SWD debug port** — bit-banged through `rust-dap`'s `BitBangSwd`
//!   transport on PB13 (SWCLK) / PB14 (SWDIO out) / PB12 (SWDIO sense).
//! * **USB composite device** — CMSIS-DAP bulk interface (v2, 64-byte
//!   packets) plus a CDC-ACM serial port, bound by the default drivers on
//!   Windows/macOS/Linux.
//! * **UART bridge** — CDC-ACM ↔ USART2 (PA2=TX, PA3=RX), RX serviced from
//!   the USART interrupt so bytes are not lost during long DAP transfers.
//!
//! The USB D+ pull-up is switched by PA15 ("RENUM", through Q1); it is held
//! open until the stack is built so the host only sees one clean attach.
#![no_std]
#![no_main]

use core::ptr::{addr_of, addr_of_mut};
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use cortex_m::asm;

// Global flag to request USB polling during long DAP operations
static USB_POLL_REQUESTED: AtomicBool = AtomicBool::new(false);

/// Target-power sense state (PA2): 0 = low, 1 = high, 2 = never sampled.
/// Sampled from both the main loop and the DAP yield callback, so an edge
/// during a long flash transfer is not missed.
static LAST_VSENSE: AtomicU8 = AtomicU8::new(2);

/// True while PA2 is configured as a power driver (output) rather than a
/// sense input. While it is on, the SSP2.1 itself is the target's only
/// power source — driven by the connect hook (power_smack_hook).
static PWR_DRIVE: AtomicBool = AtomicBool::new(false);

/// TXD polarity for the transistor switch (`!!invert` toggles). false =
/// rail ON when TXD is HIGH (NPN/N-channel low-side switch). true = rail
/// ON when TXD is LOW (PNP/P-channel high-side switch).
static TXD_INVERT: AtomicBool = AtomicBool::new(false);

/// The intended rail state of the last rail_on()/rail_off() call (or the
/// `!!invert` re-assert). `!!invert` re-drives this level with the new
/// polarity so the wire visibly changes when the flag flips.
static LAST_RAIL_ON: AtomicBool = AtomicBool::new(true);

/// The PA2 level that represents a given rail state, honouring the
/// `!!invert` polarity. The transistor's output side (the actual rail)
/// follows this with the topology the polarity message describes.
fn rail_pin_level(rail_on: bool) -> bool {
    if TXD_INVERT.load(Ordering::Relaxed) {
        !rail_on
    } else {
        rail_on
    }
}

/// Read PA2 and log a `[PWR]` line on every level change. Safe to call from
/// the main loop and from the DAP yield callback (same context). Backup for
/// the EXTI2 edge interrupt: skipped while an ISR-latched edge is waiting to
/// be logged, so the same transition is never reported twice.
fn sample_power_sense() {
    // While PA2 is a power driver the pin level is our own doing; edges are
    // still sensed (and logged) by the EXTI2 ISR.
    if PWR_DRIVE.load(Ordering::Relaxed) || PWR_EDGE.load(Ordering::Relaxed) != 0 {
        return;
    }
    let vs = PIN_VSENSE.read() as u8;
    let prev = LAST_VSENSE.swap(vs, Ordering::Relaxed);
    if prev != vs {
        if LOG_FORWARD.load(Ordering::Relaxed) {
            rust_dap::usb_log::log_status(if vs == 1 {
                "[PWR] target 3.3V sense: HIGH"
            } else {
                "[PWR] target 3.3V sense: LOW"
            });
        }
    }
}

// Target-rail power driving through PA2 (fired by the DAP_Connect hook).
// GPIO current limits apply: ~8 mA comfortable, 25 mA absolute maximum per
// pin — the target must draw no more than that (screen unplugged) and PA2
// must be the ONLY thing driving the rail while this is active.
fn rail_on() {
    LAST_RAIL_ON.store(true, Ordering::Relaxed);
    PIN_VSENSE.output_push_pull(rail_pin_level(true));
    PWR_DRIVE.store(true, Ordering::Relaxed);
}

fn rail_off() {
    LAST_RAIL_ON.store(false, Ordering::Relaxed);
    PIN_VSENSE.output_push_pull(rail_pin_level(false));
    PWR_DRIVE.store(true, Ordering::Relaxed);
}

#[allow(dead_code)] // kept for future manual control; the connect hook drives on/off/on itself
fn rail_release_to_sense() {
    PIN_VSENSE.input_pulldown();
    PWR_DRIVE.store(false, Ordering::Relaxed);
}

// Forward the [DAP]/[SWD] diagnostic log to the CDC-ACM port. Off by
// default so the port is clean for target UART traffic; toggled with
// the `!!log` command (see handle_debug_command).
static LOG_FORWARD: AtomicBool = AtomicBool::new(false);

// Mirror of rust-dap's internal HALF_CLOCK_OVERHEAD_CYCLES, used
// only to display the approximate SWD clock in `!programmer diag`.
const HALF_CLOCK_OVERHEAD: u32 = 120;

// Concrete CmsisDap type for static pointer (lifetime erased via raw pointer)
type MyCmsisDap = CmsisDap<'static, UsbBusType, SwdTransport, DAP_PACKET_SIZE>;
static mut USB_DAP_PTR: *mut () = core::ptr::null_mut();

fn usb_dap_flush() {
    unsafe {
        if !USB_DAP_PTR.is_null() {
            let dap = USB_DAP_PTR as *mut MyCmsisDap;
            (*dap).flush();
        }
    }
}

fn usb_poll_callback(_transfers_done: u32) {
    USB_POLL_REQUESTED.store(true, Ordering::Relaxed);
    // Also flush any pending response directly
    usb_dap_flush();
    // Sample the target-power rail here too: long TransferBlocks block the
    // main loop for their whole duration, and an edge during that window
    // would otherwise only be caught after the transfer ends.
    sample_power_sense();
}

use cortex_m_rt::entry;
use heapless::spsc::{Consumer, Producer, Queue};
// `pac::interrupt` provides both the `#[interrupt]` attribute macro and the
// `interrupt::USART2` enum variant the macro's expansion checks against.
use stm32f1xx_hal::pac::{self, interrupt};
use stm32f1xx_hal::prelude::*;
use stm32f1xx_hal::rcc;
use stm32f1xx_hal::serial::{
    self, Config as UartConfig, Event as UartEvent, Parity, Rx, StopBits, WordLength,
};
use stm32f1xx_hal::usb::{Peripheral as UsbPeripheral, UsbBus, UsbBusType};
use usb_device::LangID;
use usb_device::class_prelude::UsbBusAllocator;
use usb_device::device::{StringDescriptors, UsbDeviceBuilder, UsbDeviceState, UsbVidPid};
use usbd_serial::{LineCoding, ParityType, SerialPort, StopBits as LcStopBits};

use core::fmt::Write;
use rust_dap::bitbang::{BidirPin, BitBangSwd};
use rust_dap::{CmsisDap, ConnectPort, DapConfig, DapIdentity, DapTransport, Delay, SwjPins};

// ---------------------------------------------------------------------------
// Board constants (SSP2.1, see README.md for the full net table)
// ---------------------------------------------------------------------------

const SYSCLK_HZ: u32 = 72_000_000;
const DEFAULT_BAUD: u32 = 9600; // matches usbd-serial's default line coding

/// Bulk endpoint packet size for the CMSIS-DAP v2 interface (full speed).
const DAP_PACKET_SIZE: usize = 64;

/// VID:PID 6666:4444 — the identity `rust-dap` boards ship with, so probe-rs,
/// OpenOCD and pyOCD recognise the device (plus WCID/MS OS 2.0 for Windows).
const USB_VID_PID: UsbVidPid = UsbVidPid(0x6666, 0x4444);

const GPIOA_BASE: usize = 0x4001_0800;
const GPIOB_BASE: usize = 0x4001_0C00;
/// RCC APB2 enable register (base 0x4002_1000 + 0x18) — used to enable AFIO.
const RCC_APB2ENR: usize = 0x4002_1018;
/// AFIO EXTICR1 (base 0x4001_0000 + 0x08) — selects the EXTI line source port.
const AFIO_EXTICR1: usize = 0x4001_0008;
/// EXTI register block (IMR @+0x00, RTSR @+0x08, FTSR @+0x0C, PR @+0x14).
const EXTI_BASE: usize = 0x4001_0C00;

/// Independent watchdog registers (RM0008: KR/PR/RLR) and RCC CSR (reset
/// flags). Raw addresses, in the same spirit as [`RawPin`].
const IWDG_KR: usize = 0x4000_3000;
const IWDG_PR: usize = 0x4000_3004;
const IWDG_RLR: usize = 0x4000_3008;
const RCC_CSR: usize = 0x4002_1024;

/// `RCC_CSR.IWDGRSTF` (bit 29) — set when the last reset came from the IWDG,
/// i.e. the previous run panicked or wedged long enough to starve the feed.
const RCC_CSR_IWDGRSTF: u32 = 1 << 29;
/// `RCC_CSR.RMVF` (bit 24) — write 1 to clear all reset flags.
const RCC_CSR_RMVF: u32 = 1 << 24;

/// Panic: freeze with the LED solid red and let the watchdog (fed once per
/// main-loop pass) reset the board ~1 s later, so the probe re-enumerates
/// instead of staying dead until a power cycle. A steady red LED therefore
/// always means "firmware panicked".
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    PIN_LED.output_push_pull(true);
    loop {
        asm::nop(); // wait for the IWDG
    }
}

/// Start the IWDG with a ~1 s timeout (LSI ≈ 40 kHz, prescaler /64 →
/// 625 Hz → 625 reload ticks). Runs on LSI, so it keeps counting through
/// any clock or USB trouble.
fn watchdog_start() {
    unsafe {
        core::ptr::write_volatile(IWDG_KR as *mut u32, 0xCCCC); // start
        core::ptr::write_volatile(IWDG_KR as *mut u32, 0x5555); // unlock PR/RLR
        core::ptr::write_volatile(IWDG_PR as *mut u32, 4); // prescaler /64
        core::ptr::write_volatile(IWDG_RLR as *mut u32, 625); // ≈ 1 s
        core::ptr::write_volatile(IWDG_KR as *mut u32, 0xAAAA); // reload now
    }
}

/// Feed the watchdog. Called every main-loop pass; every path through the
/// loop is orders of magnitude shorter than the timeout.
#[inline(always)]
fn watchdog_feed() {
    unsafe { core::ptr::write_volatile(IWDG_KR as *mut u32, 0xAAAA) }
}

/// Raw GPIO pin (RM0008: CRL/CRH/IDR/ODR/BSRR/BRR).
///
/// The bit-banged SWD pins switch direction once per transfer, and the LED is
/// tri-state (hi-Z = off, low = green, high = red), so the HAL's type-state
/// pins are a poor fit; talking to the registers directly is both simpler and
/// faster in the hot path.
#[derive(Clone, Copy)]
struct RawPin {
    base: usize,
    pin: u8,
}

impl RawPin {
    const fn new(base: usize, pin: u8) -> Self {
        Self { base, pin }
    }

    #[inline(always)]
    fn cr_addr(&self) -> usize {
        // CRL covers pins 0..7, CRH pins 8..15.
        self.base + if self.pin < 8 { 0x00 } else { 0x04 }
    }

    /// CNF/MODE nibble for this pin: `[CNF1 CNF0 MODE1 MODE0]`.
    #[inline(always)]
    fn set_cnf_mode(&self, cnf_mode: u32) {
        let shift = (self.pin as u32 & 7) * 4;
        unsafe {
            let addr = self.cr_addr() as *mut u32;
            let v = core::ptr::read_volatile(addr);
            core::ptr::write_volatile(addr, (v & !(0xF << shift)) | ((cnf_mode & 0xF) << shift));
        }
    }

    #[inline(always)]
    fn write(&self, high: bool) {
        unsafe {
            if high {
                core::ptr::write_volatile((self.base + 0x10) as *mut u32, 1 << self.pin); // BSRR
            } else {
                core::ptr::write_volatile((self.base + 0x14) as *mut u32, 1 << self.pin); // BRR
            }
        }
    }

    #[inline(always)]
    fn read(&self) -> bool {
        unsafe { core::ptr::read_volatile((self.base + 0x08) as *const u32) & (1 << self.pin) != 0 }
    }

    /// Hi-Z floating input.
    fn input_floating(&self) {
        self.set_cnf_mode(0b0100); // CNF=01 (floating in), MODE=00 (input)
    }
    /// Input with internal pull-up (ODR=1 selects pull-up).
    fn input_pullup(&self) {
        self.write(true);
        self.set_cnf_mode(0b1000); // CNF=10 (pull in), MODE=00 (input)
    }

    /// Input with internal pull-down (ODR=0 selects pull-down). Gives a
    /// floating rail a real discharge path so the sensed level reaches LOW
    /// promptly instead of drifting down over seconds.
    fn input_pulldown(&self) {
        self.write(false);
        self.set_cnf_mode(0b1000); // CNF=10 (pull in), MODE=00 (input)
    }

    /// Push-pull output at 50 MHz, level set atomically before switching mode.
    fn output_push_pull(&self, high: bool) {
        self.write(high);
        self.set_cnf_mode(0b0011); // CNF=00 (GP out), MODE=11 (50 MHz)
    }

    /// Open-drain output at 50 MHz.
    fn output_open_drain(&self, high: bool) {
        self.write(high);
        self.set_cnf_mode(0b0111); // CNF=01 (GP OD), MODE=11 (50 MHz)
    }
}

// Target-side nets --------------------------------------------------------
const PIN_SWCLK: RawPin = RawPin::new(GPIOB_BASE, 13); // PB13 → T_SWCLK
const PIN_SWCLK_SPARE: RawPin = RawPin::new(GPIOA_BASE, 5); // PA5 → T_SWCLK, held hi-Z
const PIN_SWDIO_DRIVE: RawPin = RawPin::new(GPIOB_BASE, 14); // PB14 → T_SWDIO (drive)
const PIN_SENSE: RawPin = RawPin::new(GPIOB_BASE, 12); // PB12 ← T_SWDIO via R8
const PIN_NRESET: RawPin = RawPin::new(GPIOB_BASE, 0); // PB0 → /RST (open drain)
const PIN_VSENSE: RawPin = RawPin::new(GPIOA_BASE, 2); // PA2 = repurposed USART2 TX: target 3.3V power sense (pull-down input + EXTI2 edges, never driven)
const PIN_SWO: RawPin = RawPin::new(GPIOA_BASE, 10); // PA10 ← T_SWO, hi-Z for now

// Board-local nets --------------------------------------------------------
const PIN_LED: RawPin = RawPin::new(GPIOA_BASE, 9); // tri-state: hi-Z=off, low=green, high=red
const PIN_VMON: RawPin = RawPin::new(GPIOA_BASE, 0); // PA0, target voltage divider (unused v1)
const PIN_USB_CONNECT: RawPin = RawPin::new(GPIOA_BASE, 15); // PA15 → RENUM: high = USB attached

// ---------------------------------------------------------------------------
// rust-dap pin implementations
// ---------------------------------------------------------------------------

struct SwClk;
impl BidirPin for SwClk {
    fn set_mode_output(&mut self, high: bool) {
        PIN_SWCLK.output_push_pull(high);
    }
    fn set_mode_input(&mut self) {
        PIN_SWCLK.input_floating();
    }
    fn write(&mut self, high: bool) {
        PIN_SWCLK.write(high);
    }
    fn read(&mut self) -> bool {
        PIN_SWCLK.read()
    }
}

/// SWDIO is split across two nets: PB14 drives the line, PB12 reads it back
/// through a 100 Ω series resistor (R8). Reads always come from the sense
/// pin, which is valid both when we drive the line and when the target does.
struct SwDio;
impl BidirPin for SwDio {
    fn set_mode_output(&mut self, high: bool) {
        PIN_SWDIO_DRIVE.output_push_pull(high);
    }
    fn set_mode_input(&mut self) {
        // Release the line: the 50 MHz push-pull driver becomes Hi-Z.
        PIN_SWDIO_DRIVE.input_floating();
    }
    fn write(&mut self, high: bool) {
        PIN_SWDIO_DRIVE.write(high);
    }
    fn read(&mut self) -> bool {
        PIN_SENSE.read()
    }
}

/// nRESET as open drain: "drive high" releases the line with a weak internal
/// pull-up, "drive low" pulls it down hard. Never contends with a target that
/// holds reset low itself.
struct NReset;
impl BidirPin for NReset {
    fn set_mode_output(&mut self, high: bool) {
        if high {
            PIN_NRESET.input_pullup();
        } else {
            PIN_NRESET.output_open_drain(false);
        }
    }
    fn set_mode_input(&mut self) {
        PIN_NRESET.input_pullup();
    }
    fn write(&mut self, high: bool) {
        if high {
            PIN_NRESET.input_pullup();
        } else {
            PIN_NRESET.output_open_drain(false);
        }
    }
    fn read(&mut self) -> bool {
        PIN_NRESET.read()
    }
}

struct CortexMDelay;
impl Delay for CortexMDelay {
    fn delay_cycles(&self, cycles: u32) {
        asm::delay(cycles);
    }
}

type SwdTransport = BitBangSwd<SwClk, SwDio, NReset, CortexMDelay>;

// ---------------------------------------------------------------------------
// UART receive: USART2 interrupt → single-producer queue
// ---------------------------------------------------------------------------

type UartRx = Rx<pac::USART2>;

const UART_RX_CAP: usize = 256;

static mut UART_RX_QUEUE: Queue<u8, UART_RX_CAP> = Queue::new();
static mut UART_RX: Option<UartRx> = None;
static mut UART_RX_PRODUCER: Option<Producer<'static, u8>> = None;

/// Power-rail edge latched by the EXTI2 ISR: 0 = none, 1 = rail fell to
/// LOW, 2 = rail rose to HIGH. The ISR records it and returns; the main
/// context emits the `[PWR]` log line, because the usb_log ring's lock is
/// not ISR-safe (an ISR spinning on it would starve the watchdog).
static PWR_EDGE: AtomicU8 = AtomicU8::new(0);

#[interrupt]
fn EXTI2() {
    // Clear the pending bit (both edges share one EXTI line; a burst of
    // edges collapses to the latest level, which is what we log).
    unsafe {
        core::ptr::write_volatile((EXTI_BASE + 0x14) as *mut u32, 1 << 2);
    }
    let level = PIN_VSENSE.read() as u8; // 0 = low, 1 = high
    PWR_EDGE.store(level + 1, Ordering::Relaxed);
    // Keep the poller's last state in sync so the backup sampler will not
    // log the same transition again.
    LAST_VSENSE.store(level, Ordering::Relaxed);
}

#[interrupt]
fn USART2() {
    // Safety: the ISR only touches UART_RX / UART_RX_PRODUCER, main() only
    // touches the consumer half; heapless::spsc makes that safe.
    unsafe {
        let rx = &mut *addr_of_mut!(UART_RX);
        let producer = &mut *addr_of_mut!(UART_RX_PRODUCER);
        if let (Some(rx), Some(producer)) = (rx.as_mut(), producer.as_mut()) {
            while let Ok(byte) = rx.read() {
                producer.enqueue(byte).ok(); // drop when the host isn't draining
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// 96-bit factory unique ID (RM0008 §Device electronic signature) as a hex
/// string — used as both the USB serial number and the CMSIS-DAP serial.
fn device_serial_number() -> &'static str {
    const UID: usize = 0x1FFF_F7E8;
    static mut SERIAL: [u8; 24] = [b'0'; 24];
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    unsafe {
        let serial = &mut *addr_of_mut!(SERIAL);
        for (i, chunk) in serial.chunks_mut(2).enumerate() {
            let byte = core::ptr::read_volatile((UID + i) as *const u8);
            chunk[0] = HEX[(byte >> 4) as usize];
            chunk[1] = HEX[(byte & 0xF) as usize];
        }
        core::str::from_utf8_unchecked(&*addr_of!(SERIAL))
    }
}

/// Map the CDC line coding onto an STM32 USART frame configuration.
///
/// F1 USARTs only offer 8/9-bit words, so 5..=7 data-bit requests fall back
/// to 8 (parity then makes it the standard 8+N framed as a 9-bit word).
fn uart_config_from_line_coding(lc: &LineCoding) -> UartConfig {
    let parity = match lc.parity_type() {
        ParityType::Even => Parity::ParityEven,
        ParityType::Odd => Parity::ParityOdd,
        _ => Parity::ParityNone, // Mark/Space unsupported on F1 → no parity
    };
    let has_parity = !matches!(
        lc.parity_type(),
        ParityType::None | ParityType::Mark | ParityType::Space
    );

    // With parity enabled the word is one bit wider: 8 data + parity → 9-bit
    // word, 7 data + parity → 8-bit word. Without parity only 9 is special.
    let wordlength = match (has_parity, lc.data_bits()) {
        (false, 9) => WordLength::Bits9,
        (false, _) => WordLength::Bits8,
        (true, 7) => WordLength::Bits8,
        (true, _) => WordLength::Bits9,
    };

    let stopbits = match lc.stop_bits() {
        LcStopBits::Two => StopBits::STOP2,
        LcStopBits::OnePointFive => StopBits::STOP1P5,
        LcStopBits::One => StopBits::STOP1,
    };

    UartConfig::default()
        .baudrate(lc.data_rate().bps())
        .wordlength(wordlength)
        .parity(parity)
        .stopbits(stopbits)
}

// ---------------------------------------------------------------------------
// Debug command handler for !programmer commands on CDC-ACM
// ---------------------------------------------------------------------------

fn handle_debug_command(
    cmd: &str,
    usb_serial: &mut SerialPort<'_, UsbBusType>,
    usb_dap: &mut CmsisDap<'_, UsbBusType, SwdTransport, DAP_PACKET_SIZE>,
) {
    let cmd = cmd.trim();

    // `!!log` toggles forwarding of the [DAP]/[SWD] diagnostic log to
    // this port. Off by default so target UART data has the port to
    // itself; type it again to turn it back off.
    if cmd == "!!log" || cmd.starts_with("!!log ") {
        let on = !LOG_FORWARD.load(Ordering::Relaxed);
        LOG_FORWARD.store(on, Ordering::Relaxed);
        let msg: &[u8] = if on {
            b"[log] forwarding enabled (type !!log to disable)\r\n"
        } else {
            b"[log] forwarding disabled\r\n"
        };
        let _ = usb_serial.write(msg);
        return;
    }

    // `!!invert` — toggles the TXD polarity the rail driver uses, so both
    // transistor topologies work: NORMAL (rail ON = TXD HIGH) suits an NPN
    // low-side switch; INVERTED (rail ON = TXD LOW) suits a PNP high-side
    // switch. The message states which transistor kind matches the mode.
    if cmd == "!!invert" || cmd.starts_with("!!invert ") {
        let inverted = !TXD_INVERT.load(Ordering::Relaxed);
        TXD_INVERT.store(inverted, Ordering::Relaxed);
        // Re-apply the current intended rail state with the new polarity,
        // driving the pin immediately — flipping the flag is how the
        // transistor stage gets bench-tested, so the wire must move.
        let on = LAST_RAIL_ON.load(Ordering::Relaxed);
        PIN_VSENSE.output_push_pull(rail_pin_level(on));
        PWR_DRIVE.store(true, Ordering::Relaxed);
        let level = rail_pin_level(on);
        let msg: &[u8] = if inverted {
            b"[log] TXD polarity: INVERTED (rail ON = TXD LOW).\r\n\
              Use a PNP high-side switch (e.g. 2N3906) or a P-channel MOSFET:\r\n\
              emitter/source -> the SSP2.1's own 3.3V, collector/drain -> the\r\n\
              target 3.3V wire, base/gate -> TXD through ~1k. TXD LOW = power ON.\r\n"
        } else {
            b"[log] TXD polarity: NORMAL (rail ON = TXD HIGH).\r\n\
              Use an NPN low-side switch (e.g. 2N3904) or an N-channel MOSFET:\r\n\
              emitter/source -> GND, collector/drain -> the target's GND wire,\r\n\
              base/gate -> TXD through ~1k, target 3.3V wired straight to the\r\n\
              SSP2.1's 3.3V. TXD HIGH = power ON.\r\n"
        };
        let _ = usb_serial.write(msg);
        let mut line = heapless::String::<96>::new();
        core::write!(
            line,
            "[log] TXD now driven to {} (rail {} with this polarity)\r\n",
            if level { "HIGH" } else { "LOW" },
            if on { "ON" } else { "OFF" }
        )
        .ok();
        let _ = usb_serial.write(line.as_bytes());
        return;
    }

    if !cmd.starts_with("!programmer") {
        return;
    }
    let args = &cmd["!programmer".len()..].trim();
    let first_arg = args.split_whitespace().next().unwrap_or("");
    let first_arg = match first_arg {
        "help" | "HELP" | "Help" => "help",
        "status" | "STATUS" | "Status" => "status",
        "pins" | "PINS" | "Pins" => "pins",
        "config" | "CONFIG" | "Config" => "config",
        "transport" | "TRANSPORT" | "Transport" => "transport",
        "reset" | "RESET" | "Reset" => "reset",
        "connect" | "CONNECT" | "Connect" => "connect",
        "disconnect" | "DISCONNECT" | "Disconnect" => "disconnect",
        "diag" | "DIAG" | "Diag" => "diag",
        "swdio" | "SWDIO" | "Swdio" => "swdio",
        _ => first_arg,
    };
    let mut response = heapless::String::<256>::new();

    match first_arg {
        "help" | "" => {
            core::write!(
                response,
                "Available commands:\r\n\
                  !programmer help        - Show this help\r\n\
                  !programmer status      - Show CMSIS-DAP status\r\n\
                  !programmer pins        - Show SWJ pin state\r\n\
                  !programmer config      - Show SWD config\r\n\
                  !programmer transport   - Show transport debug info\r\n\
                  !programmer reset       - Reset target via nRESET\r\n\
                  !programmer connect     - Connect to target (SWD)\r\n\
                  !programmer disconnect  - Disconnect from target\r\n\
                  !programmer diag        - Show SWD diagnostic counters\r\n\
                  !programmer swdio       - Read raw SWD pin states\r\n\
                  !!log                   - Toggle [DAP]/[SWD] log forwarding\r\n\
                  !!invert                - Toggle TXD polarity for the power switch\r\n"
            )
            .ok();
        }
        "status" => {
            let dispatcher = usb_dap.dispatcher();
            let active = dispatcher.active_port();
            let config = dispatcher.config();
            core::write!(
                response,
                "CMSIS-DAP Status:\r\n\
                  Active port: {:?}\r\n\
                  Core clock: {} Hz\r\n\
                  Packet size: {} bytes\r\n\
                  Retry count: {}\r\n\
                  Match retry: {}\r\n",
                active,
                config.core_clock_hz,
                config.identity.packet_count,
                config.retry_count,
                config.match_retry_count
            )
            .ok();
        }
        "pins" => {
            // Read current pin states
            let core_clock_hz = usb_dap.dispatcher().config().core_clock_hz;
            let temp_config = DapConfig {
                core_clock_hz,
                ..Default::default()
            };
            let pins_result = {
                let transport = usb_dap.transport();
                transport.swj_pins(
                    &temp_config,
                    SwjPins::empty(),
                    SwjPins::TCK_SWDCLK | SwjPins::TMS_SWDIO | SwjPins::N_RESET,
                    1000,
                )
            };
            match pins_result {
                Ok(pins) => {
                    core::write!(
                        response,
                        "SWJ Pin State:\r\n\
                          SWCLK: {}\r\n\
                          SWDIO: {}\r\n\
                          nRESET: {}\r\n",
                        pins.contains(SwjPins::TCK_SWDCLK),
                        pins.contains(SwjPins::TMS_SWDIO),
                        pins.contains(SwjPins::N_RESET)
                    )
                    .ok();
                }
                Err(e) => {
                    core::write!(response, "Error reading pins: {:?}\r\n", e).ok();
                }
            }
        }
        "config" => {
            let config = usb_dap.dispatcher().config();
            core::write!(
                response,
                "SWD Configuration:\r\n\
                  clock_wait_cycles: {}\r\n\
                  idle_cycles: {}\r\n\
                  turn_around_cycles: {}\r\n\
                  always_generate_data_phase: {}\r\n\
                  idle_cycles (JTAG): {}\r\n\
                  clock_wait_cycles (JTAG): {}\r\n",
                config.swd.clock_wait_cycles,
                config.swd.idle_cycles,
                config.swd.turn_around_cycles,
                config.swd.always_generate_data_phase,
                config.jtag.idle_cycles,
                config.jtag.clock_wait_cycles
            )
            .ok();
        }
        "transport" => {
            let transport = usb_dap.transport();
            let mut out = heapless::String::<512>::new();
            transport.diag_report(&mut out);
            if out.is_empty() {
                core::write!(response, "No transport diagnostics available\r\n").ok();
            } else {
                core::write!(response, "Transport Diagnostics:\r\n{}", out).ok();
            }
        }
        "reset" => {
            let core_clock_hz = usb_dap.dispatcher().config().core_clock_hz;
            let temp_config = DapConfig {
                core_clock_hz,
                ..Default::default()
            };
            let _ = {
                let transport = usb_dap.transport();
                // Assert reset (drive low)
                let _ = transport.swj_pins(&temp_config, SwjPins::empty(), SwjPins::N_RESET, 10000);
                // Release reset (drive high via pull-up)
                transport.swj_pins(&temp_config, SwjPins::N_RESET, SwjPins::N_RESET, 10000)
            };
            core::write!(response, "Target reset pulsed\r\n").ok();
        }
        "connect" => {
            let core_clock_hz = usb_dap.dispatcher().config().core_clock_hz;
            let temp_config = DapConfig {
                core_clock_hz,
                ..Default::default()
            };
            let connect_result = {
                let transport = usb_dap.transport();
                transport.connect(ConnectPort::Swd, &temp_config)
            };
            match connect_result {
                Ok(port) => {
                    core::write!(response, "Connected to target via {:?}\r\n", port).ok();
                }
                Err(e) => {
                    core::write!(response, "Connect failed: {:?}\r\n", e).ok();
                }
            }
        }
        "disconnect" => {
            let core_clock_hz = usb_dap.dispatcher().config().core_clock_hz;
            let temp_config = DapConfig {
                core_clock_hz,
                ..Default::default()
            };
            let disconnect_result = {
                let transport = usb_dap.transport();
                transport.disconnect(&temp_config)
            };
            match disconnect_result {
                Ok(()) => {
                    core::write!(response, "Disconnected from target\r\n").ok();
                }
                Err(e) => {
                    core::write!(response, "Disconnect failed: {:?}\r\n", e).ok();
                }
            }
        }
        "swdio" => {
            // Release the SWDIO drive so the target (if powered and
            // connected) can pull the line, then read back the raw
            // pin levels. A healthy, powered target holds SWDIO high
            // through its internal pull-up; a floating line means the
            // target is unpowered or the cable is not seated.
            PIN_SWDIO_DRIVE.input_floating();
            PIN_SWCLK.input_floating();
            asm::delay(SYSCLK_HZ / 200_000); // ~5 us settle
            let sense = PIN_SENSE.read();
            let drive = PIN_SWDIO_DRIVE.read();
            let clk = PIN_SWCLK.read();
            let nrst = PIN_NRESET.read();
            core::write!(
                response,
                "SWD Pin State (raw):\r\n\
                  SWDIO sense PB12: {} (target line)\r\n\
                  SWDIO drive PB14: {}\r\n\
                  SWCLK      PB13: {}\r\n\
                  nRESET     PB0: {}\r\n\
                  3.3V sense PA2: {} (target power rail)\r\n\
                  (sense=1 means target is pulling SWDIO high)\r\n",
                sense as u8,
                drive as u8,
                clk as u8,
                nrst as u8,
                PIN_VSENSE.read() as u8
            )
            .ok();
        }
        "diag" => {
            let dispatcher = usb_dap.dispatcher();
            let (transfers, errors, retries) = dispatcher.diagnostics();
            let config = dispatcher.config();
            // Approximate current SWD clock from the wait-cycle
            // setting: full SWCLK period = 2 * (wait + overhead).
            let wait = config.swd.clock_wait_cycles;
            let swd_hz = if wait + HALF_CLOCK_OVERHEAD > 0 {
                config.core_clock_hz / (2 * (wait + HALF_CLOCK_OVERHEAD))
            } else {
                0
            };
            core::write!(
                response,
                "SWD Diagnostics:\r\n\
                  Transfers:   {}\r\n\
                  Errors:      {}\r\n\
                  WAIT retries:{}\r\n\
                  SWD clock:   {} Hz (wait={} cycles)\r\n\
                  Turnaround:  {} cycles\r\n\
                  Retry count: {}\r\n\
                  Match retry: {}\r\n",
                transfers,
                errors,
                retries,
                swd_hz,
                wait,
                config.swd.turn_around_cycles,
                config.retry_count,
                config.match_retry_count
            )
            .ok();
        }
        _ => {
            core::write!(response, "Unknown command. Use '!programmer help'\r\n").ok();
        }
    }

    // Send response back over CDC-ACM
    let _ = usb_serial.write(response.as_bytes());
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();

    // Watchdog first so even an early hang is recovered. A ~1 s no-feed
    // means panic or wedge: the MCU resets and re-enumerates over USB
    // instead of staying dead until a power cycle. If the previous run
    // tripped it, blink red three times so the failure is visible without
    // a debugger, then clear the reset flags and carry on.
    watchdog_start();
    if unsafe { core::ptr::read_volatile(RCC_CSR as *const u32) } & RCC_CSR_IWDGRSTF != 0 {
        for _ in 0..3 {
            PIN_LED.output_push_pull(true);
            asm::delay(8_000_000 / 20); // still HSI 8 MHz here: ~50 ms
            PIN_LED.input_floating();
            asm::delay(8_000_000 / 20);
        }
        unsafe {
            let csr = core::ptr::read_volatile(RCC_CSR as *const u32);
            core::ptr::write_volatile(RCC_CSR as *mut u32, csr | RCC_CSR_RMVF);
        }
    }

    // 8 MHz HSE → 72 MHz SYSCLK; USB clock = PLL/1.5 = 48 MHz.
    let mut flash = dp.FLASH.constrain();
    let mut rcc = dp.RCC.freeze(
        rcc::Config::hse(8.MHz()).sysclk(72.MHz()).pclk1(36.MHz()),
        &mut flash.acr,
    );
    assert!(rcc.clocks.usbclk_valid());
    let clocks = rcc.clocks;

    let mut gpioa = dp.GPIOA.split(&mut rcc);
    let _gpiob = dp.GPIOB.split(&mut rcc); // just enables the GPIOB clock

    // Park every raw-access pin before anything can drive them.
    PIN_SWCLK.input_floating();
    PIN_SWCLK_SPARE.input_floating(); // PA5 shares T_SWCLK with PB13 — must stay Hi-Z
    PIN_SWDIO_DRIVE.input_floating();
    PIN_SENSE.input_floating();
    PIN_NRESET.input_pullup(); // keep target nRESET deasserted
    PIN_SWO.input_floating();
    PIN_LED.input_floating(); // both LEDs off until USB configures
    PIN_VMON.input_floating();
    // Hold USB detached (D+ pull-up open) until the stack is built. PA15 is
    // JTDI at reset with an internal pull-up, so make it an output now.
    PIN_USB_CONNECT.output_push_pull(false);

    // USART2: PA2 = TX (AF push-pull), PA3 = RX (default input).
    let uart_tx_pin = gpioa.pa2.into_alternate_push_pull(&mut gpioa.crl);
    let uart_rx_pin = gpioa.pa3;
    let mut uart = dp.USART2.serial(
        (uart_tx_pin, uart_rx_pin),
        UartConfig::default().baudrate(DEFAULT_BAUD.bps()),
        &mut rcc,
    );
    uart.listen(UartEvent::Rxne);
    // listen() only sets RXNEIE inside the USART; the interrupt stays
    // masked in the NVIC, so without this unmask the RX ISR never runs
    // and the UART bridge would receive nothing at all.
    unsafe { cortex_m::peripheral::NVIC::unmask(pac::Interrupt::USART2) };
    let (mut uart_tx, uart_rx) = uart.split(); // TX half is unused: PA2 is the power-sense input now
    // PA2 is repurposed this version: the UART bridge is RX-only and the
    // old TX pin is the target 3.3V power-sense input. Override the HAL's
    // alternate-function setup with an input that has an internal pull-down —
    // it must NEVER be driven, the target rail is driven by someone else.
    // (The baud-rate reconfigure path re-asserts this below, since it
    // rewrites CRL.) The pull-down gives the rail a discharge path so the
    // level actually drops to LOW when power goes off instead of floating
    // down over ~8 s.
    PIN_VSENSE.input_pulldown();
    // EXTI2 on PA2: interrupt on both edges so every power-rail transition
    // is captured exactly, even during long DAP transfers. Raw registers:
    // enable the AFIO clock, route EXTI2 to port A (0), unmask the line and
    // enable both edge triggers, then unmask the NVIC line.
    unsafe {
        let apb2enr = RCC_APB2ENR as *mut u32;
        core::ptr::write_volatile(apb2enr, core::ptr::read_volatile(apb2enr) | 1); // AFIOEN
        // EXTICR1 bits 4..7 select the EXTI2 source port; 0 = port A
        // (the reset value, set explicitly so this works even if some
        // other code has remapped it).
        let exticr1 = AFIO_EXTICR1 as *mut u32;
        core::ptr::write_volatile(exticr1, core::ptr::read_volatile(exticr1) & !(0xF << 4));
        let exti = EXTI_BASE as *mut u32;
        core::ptr::write_volatile(exti, core::ptr::read_volatile(exti) | (1 << 2)); // IMR
        core::ptr::write_volatile(exti.add(2), core::ptr::read_volatile(exti.add(2)) | (1 << 2)); // RTSR (rising)
        core::ptr::write_volatile(exti.add(3), core::ptr::read_volatile(exti.add(3)) | (1 << 2)); // FTSR (falling)
        cortex_m::peripheral::NVIC::unmask(pac::Interrupt::EXTI2);
    }

    let mut uart_rx_consumer: Consumer<'static, u8>;
    unsafe {
        addr_of_mut!(UART_RX).write(Some(uart_rx));
        let (producer, consumer) = (&mut *addr_of_mut!(UART_RX_QUEUE)).split();
        addr_of_mut!(UART_RX_PRODUCER).write(Some(producer));
        uart_rx_consumer = consumer;
    }

    // USB: PA11 = D-, PA12 = D+ (passed to the driver so it owns the pins).
    // `UsbBus::new` already returns the `UsbBusAllocator`.
    let usb_bus: UsbBusAllocator<UsbBusType> = UsbBus::new(UsbPeripheral {
        usb: dp.USB,
        pin_dm: gpioa.pa11,
        pin_dp: gpioa.pa12,
    });

    let serial_number = device_serial_number();

    let transport = SwdTransport::new(SwClk, SwDio, NReset, CortexMDelay);
    let dap_config = DapConfig::new(
        DapIdentity {
            vendor: "superSimpleProg",
            product: "CMSIS-DAP",
            serial_number,
            firmware_version: env!("CARGO_PKG_VERSION"),
            product_firmware_version: env!("GIT_REV"),
            packet_count: 1,
        },
        SYSCLK_HZ,
    );

    let mut usb_serial = SerialPort::new(&usb_bus);
    let mut usb_dap: CmsisDap<'_, UsbBusType, SwdTransport, DAP_PACKET_SIZE> =
        CmsisDap::new(&usb_bus, transport, dap_config);

    // Set yield callback for USB polling during long TransferBlock operations
    usb_dap.dispatcher_mut().config_mut().yield_callback = Some(usb_poll_callback);
    // Fire the power smack on every DAP_Connect, before the SWD sequence
    usb_dap.dispatcher_mut().config_mut().connect_callback = Some(power_smack_hook);

    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, USB_VID_PID)
        .device_class(0xEF) // Miscellaneous ...
        .device_sub_class(0x02) // ... Common Class ...
        .device_protocol(0x01) // ... Interface Association Descriptor
        .composite_with_iads()
        .max_packet_size_0(64)
        .unwrap()
        .strings(&[StringDescriptors::new(LangID::EN_US)
            .manufacturer("superSimpleProg")
            .product("CMSIS-DAP")
            .serial_number(serial_number)])
        .unwrap()
        .build();

    // Set static pointer to CmsisDap for flush callback (lifetime erased via raw pointer)
    unsafe {
        USB_DAP_PTR = &mut usb_dap as *mut _ as *mut ();
    }

    // Attach to the host now that the USB stack is built: closing Q1 pulls
    // D+ up through R13 and the host sees a fresh device.
    asm::delay(SYSCLK_HZ / 100); // ~10 ms of silence so the host re-enumerates
    PIN_USB_CONNECT.write(true);

    // Line coding the UART is currently set to. Starts as the firmware
    // default (9600 8N1) which matches usbd-serial's default line coding, so
    // no reconfigure happens until the host actually asks for something else.
    let mut lc_key_last: (u32, u8, u8, u8) = (DEFAULT_BAUD, 8, 0, 0);
    let mut tx_backlog: Queue<u8, 256> = Queue::new();
    let mut pending_in: Queue<u8, 64> = Queue::new();
    // Staged [DAP]/[SWD] log bytes the CDC IN endpoint would not accept
    // this pass; holding them (instead of dropping) keeps lines intact.
    let mut log_stage = [0u8; 128];
    let mut log_stage_len = 0usize;
    let mut led_active = false;
    let mut activity = 0u32;
    let mut read_buf = [0u8; 64];

    // Reproduce the vendor tool's attach behaviour over PA2: smack the
    // target rail ON 33 ms / OFF 110 ms / ON 33 ms so the SWD sequence that
    // follows DAP_Connect talks to a freshly booted chip. GPIO current
    // limits apply — see rail_on().
    fn power_smack_hook() {
        rail_on();
        asm::delay(SYSCLK_HZ / 1000 * 33);
        rail_off();
        asm::delay(SYSCLK_HZ / 1000 * 110);
        rail_on();
        asm::delay(SYSCLK_HZ / 1000 * 33);
        // Rail stays ON: from here the target is powered by PA2 and the
        // host's connect sequence (line reset, 0xE79E, DPIDR) runs against
        // a freshly booted chip. EXTI2 logs every edge as [PWR] (edge).
    }

    // Debug command parser state for !programmer commands on CDC-ACM
    let mut debug_cmd_buf = [0u8; 64];
    let mut debug_cmd_len = 0usize;

    loop {
        // 0. Watchdog: any wedge (panic, runaway retry loop, stuck ISR)
        //    stops this feed and resets the board within ~1 s.
        watchdog_feed();

        // 1. USB service: control transfers, endpoint events, class callbacks
        //    (CmsisDap's OUT data is collected here).
        let bus_activity = usb_dev.poll(&mut [&mut usb_serial, &mut usb_dap]);

        // 2. Execute at most one pending CMSIS-DAP command. (The USB stack is
        //    not polled for the duration of the transfer; the USART interrupt
        //    keeps running, and step 4 absorbs up to 256 bytes meanwhile.)
        usb_dap.process().ok();

        // 2b. If a long TransferBlock requested a USB poll, service the USB stack
        //     to prevent host timeouts/NAKs during large flash operations.
        if USB_POLL_REQUESTED.load(Ordering::Relaxed) {
            USB_POLL_REQUESTED.store(false, Ordering::Relaxed);
            usb_dev.poll(&mut [&mut usb_serial, &mut usb_dap]);
        }

        // 2c. Drain the [DAP]/[SWD] log onto the CDC port — only when the
        //     user asked for it with `!!log`, so the port stays clean for
        //     target UART traffic by default. A staging buffer holds bytes
        //     the endpoint would not take this pass: dropping a partial
        //     write (as the old direct write did) tears lines mid-stream.
        if LOG_FORWARD.load(Ordering::Relaxed) {
            // Refill the staging buffer from the ring.
            if log_stage_len < log_stage.len() {
                let n = rust_dap::usb_log::log_take(&mut log_stage[log_stage_len..]);
                log_stage_len += n;
            }
            // Push as much as the endpoint accepts this pass; the rest
            // stays staged so no bytes (or line fragments) are lost.
            if log_stage_len > 0 {
                match usb_serial.write(&log_stage[..log_stage_len]) {
                    Ok(written) => {
                        log_stage.copy_within(written..log_stage_len, 0);
                        log_stage_len -= written;
                    }
                    Err(_) => {} // endpoint full — retry next loop
                }
            }
        }

        // 2d. Target-power sense: EXTI2 latches every PA2 edge in the ISR
        //     (no blind window during long transfers); here the latched edge
        //     becomes a [PWR] line, and sample_power_sense stays as a backup.
        let edge = PWR_EDGE.swap(0, Ordering::Relaxed);
        if edge != 0 && LOG_FORWARD.load(Ordering::Relaxed) {
            rust_dap::usb_log::log_status(if edge == 2 {
                "[PWR] target 3.3V sense: HIGH (edge)"
            } else {
                "[PWR] target 3.3V sense: LOW (edge)"
            });
        }
        sample_power_sense();

        // 3. Host → target: read CDC-ACM once, then route each byte
        //    either to the UART bridge or to the debug command parser.
        //    (Reading twice in a row would starve the second reader:
        //    the first read consumes all available bytes.)
        if tx_backlog.capacity() - tx_backlog.len() >= read_buf.len() {
            if let Ok(count) = usb_serial.read(&mut read_buf) {
                for &byte in &read_buf[..count] {
                    // Debug commands start with '!' — intercept them
                    // before forwarding to the UART bridge.
                    if byte == b'!' && debug_cmd_len == 0 {
                        debug_cmd_buf[0] = byte;
                        debug_cmd_len = 1;
                        continue;
                    }
                    if debug_cmd_len > 0 {
                        // Accumulating a debug command.
                        if debug_cmd_len < debug_cmd_buf.len() {
                            debug_cmd_buf[debug_cmd_len] = byte;
                            debug_cmd_len += 1;
                        } else {
                            debug_cmd_len = 0; // overflow: discard
                        }
                        if byte == b'\n' || byte == b'\r' {
                            let cmd_str =
                                core::str::from_utf8(&debug_cmd_buf[..debug_cmd_len]).unwrap_or("");
                            handle_debug_command(cmd_str, &mut usb_serial, &mut usb_dap);
                            debug_cmd_len = 0;
                            // Flush the response immediately by polling USB
                            usb_dev.poll(&mut [&mut usb_serial, &mut usb_dap]);
                        }
                    } else {
                        // Normal UART bridge traffic: discarded, the bridge
                        // TX direction is gone this version (PA2 = power
                        // sense input now).
                        tx_backlog.enqueue(byte).ok();
                    }
                }
            }
        }
        // Host → target UART out is REMOVED this version: PA2 (the old
        // USART2 TX) is repurposed as the target 3.3V power-sense input, so
        // bytes enqueued here would have nowhere to go. The backlog is
        // simply drained instead of written to the dead USART.
        while let Some(_) = tx_backlog.dequeue() {}
        let _ = &tx_backlog;

        // 4. Target → host: IRQ-captured bytes → staging → CDC IN. The staging
        //    queue holds bytes that arrive while the USB IN buffer is full, so
        //    a slow host reader can't make us drop data. Only while DTR is
        //    asserted (otherwise drain so the queues can't stall).
        if usb_serial.dtr() {
            // Refill the staging queue from the IRQ queue.
            while pending_in.capacity() - pending_in.len() > 0 {
                match uart_rx_consumer.dequeue() {
                    Some(byte) => {
                        pending_in.enqueue(byte).ok();
                    }
                    None => break,
                }
            }
            // Copy a chunk out of the staging ring and push it into USB.
            let mut chunk = [0u8; 64];
            let mut n = 0;
            for &byte in pending_in.iter() {
                if n == chunk.len() {
                    break;
                }
                chunk[n] = byte;
                n += 1;
            }
            if n > 0 {
                match usb_serial.write(&chunk[..n]) {
                    Ok(written) => {
                        // Dequeue exactly what the endpoint accepted.
                        for _ in 0..written {
                            pending_in.dequeue();
                        }
                    }
                    Err(_) => {} // IN buffer full — retry next loop
                }
            }
        } else {
            while uart_rx_consumer.dequeue().is_some() {}
            while pending_in.dequeue().is_some() {}
        }

        // 5. Apply the host's line coding to USART2 when it changes (baud,
        //    parity, stop bits, data bits all count).
        let lc = usb_serial.line_coding();
        let lc_key = (
            lc.data_rate(),
            lc.data_bits(),
            lc.parity_type() as u8,
            lc.stop_bits() as u8,
        );
        // pclk1 = 36 MHz: the BRR divisor is u16 and must land in 16..=65535,
        // so only these rates are safe to program (the HAL asserts otherwise).
        let rate_ok = (550..=2_200_000).contains(&lc.data_rate());
        if lc_key != lc_key_last && rate_ok {
            // Park the RX half so reconfigure() can borrow it; the ISR sees
            // None and drops any byte arriving in this microsecond window.
            let parked_rx = unsafe { (&mut *addr_of_mut!(UART_RX)).take() };
            if let Some(mut rx) = parked_rx {
                let cfg = uart_config_from_line_coding(lc);
                let applied = serial::reconfigure(&mut uart_tx, &mut rx, cfg, &clocks).is_ok();
                unsafe { addr_of_mut!(UART_RX).write(Some(rx)) };
                // reconfigure() rewrites CRL and would put PA2 back into
                // alternate TX mode — on the 3.3V rail that is dangerous,
                // so the floating-input sense config is re-asserted here.
                PIN_VSENSE.input_pulldown();
                if applied {
                    lc_key_last = lc_key;
                }
                // else: TX still busy — retry next loop with the RX parked again.
            }
        }

        // 6. LED: Hi-Z (off) until configured, then green with a red blip
        //    while USB traffic is in flight.
        if usb_dev.state() == UsbDeviceState::Configured {
            if !led_active {
                PIN_LED.output_push_pull(false); // green
                led_active = true;
            }
            if bus_activity {
                activity = 30_000;
            }
            PIN_LED.write(activity > 0);
            activity = activity.saturating_sub(1);
        } else if led_active {
            PIN_LED.input_floating();
            led_active = false;
        }
    }
}
