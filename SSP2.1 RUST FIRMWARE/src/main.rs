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
//!   the USART interrupt so bytes are not lost during long DAP transfers,
//!   and forwarded to the host from the main loop *and* from the DAP yield
//!   callback so a transfer cannot stall the bridge.
//! * **Status LED** — PA9 is a tri-state COM/CON pair (hi-Z = off, low =
//!   green, high = red); green brightness is a TIM1_CH2 open-drain PWM
//!   settable live with `!!led [0-100]`.
//!
//! The USB D+ pull-up is switched by PA15 ("RENUM", through Q1); it is held
//! open until the stack is built so the host only sees one clean attach.
#![no_std]
#![no_main]

use core::ptr::{addr_of, addr_of_mut};
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use cortex_m::asm;

// Global flag to request USB polling during long DAP operations
static USB_POLL_REQUESTED: AtomicBool = AtomicBool::new(false);

// Forward the [DAP]/[SWD] diagnostic log to the CDC-ACM port. Off by
// default so the port is clean for target UART traffic; toggled with
// the `!!log` command (see handle_debug_command).
static LOG_FORWARD: AtomicBool = AtomicBool::new(false);

// Set by `!programmer update`; the main loop flushes the reply, detaches USB,
// records the backup-domain magic and resets into the updater image.
static UPDATE_REQUESTED: AtomicBool = AtomicBool::new(false);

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
    // A long TransferBlock holds the main loop for its whole duration, so
    // keep the UART bridge pumping here — otherwise target UART bytes would
    // sit in the RX queue until the entire flash operation finished.
    uart_to_usb_pump();
}

use cortex_m_rt::entry;
use heapless::spsc::{Consumer, Producer, Queue};
use nb::Error as NbError;
// `pac::interrupt` provides both the `#[interrupt]` attribute macro and the
// `interrupt::USART2` enum variant the macro's expansion checks against.
use stm32f1xx_hal::pac::{self, interrupt};
use stm32f1xx_hal::prelude::*;
use stm32f1xx_hal::rcc;
use stm32f1xx_hal::serial::{
    self, Config as UartConfig, Event as UartEvent, Parity, Rx, StopBits, WordLength,
};
use stm32f1xx_hal::timer::{Channel as TimerChannel, Timer};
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

// ---------------------------------------------------------------------------
// USB updater handoff
// ---------------------------------------------------------------------------
//
// The drag-and-drop updater is a separate image in the top 20 KB of flash.
// `!programmer update` leaves a magic in the backup domain and resets; the
// early check in main() jumps to the updater before taking the PAC or
// starting the watchdog.

/// Reset vector / vector table of the updater image.
const BOOT_BASE: usize = 0x0800_B000;
const BOOT_SIZE: usize = 20 * 1024;

/// BKP_DR1 magic. Any non-zero 16-bit value works; this one is easy to spot.
const BKP_MAGIC: u16 = 0x5AA5;

/// Raw backup-domain registers (RM0008: RCC_APB1ENR, PWR_CR, BKP_DR1).
const RCC_APB1ENR: usize = 0x4002_101C;
const PWR_CR: usize = 0x4000_7000;
const BKP_DR1: usize = 0x4000_6C04;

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

/// Enable write access to the backup domain (PWREN/BKPEN + DBP). The backup
/// registers survive a system reset, which is how the updater handoff is
/// signalled without relying on RAM contents.
unsafe fn backup_domain_enable() {
    unsafe {
        let apb1enr = RCC_APB1ENR as *mut u32;
        let v = core::ptr::read_volatile(apb1enr);
        core::ptr::write_volatile(apb1enr, v | (1 << 28) | (1 << 27)); // PWREN | BKPEN

        let pwr_cr = PWR_CR as *mut u32;
        core::ptr::write_volatile(pwr_cr, core::ptr::read_volatile(pwr_cr) | (1 << 8)); // DBP
    }
}

#[inline(always)]
unsafe fn bkp_magic() -> u16 {
    unsafe { core::ptr::read_volatile(BKP_DR1 as *const u16) }
}

#[inline(always)]
unsafe fn bkp_set(value: u16) {
    unsafe { core::ptr::write_volatile(BKP_DR1 as *mut u16, value) }
}

/// Validate the updater's vector table before jumping, so a missing or
/// corrupt bootloader image cannot lock the board out of its own app.
fn bootloader_is_valid() -> bool {
    let sp = unsafe { core::ptr::read_volatile(BOOT_BASE as *const u32) };
    let rv = unsafe { core::ptr::read_volatile((BOOT_BASE + 4) as *const u32) };
    let rv_addr = rv & !1;
    (0x2000_0000..=0x2000_5000).contains(&sp)
        && sp % 8 == 0
        && (BOOT_BASE as u32..(BOOT_BASE + BOOT_SIZE) as u32).contains(&rv_addr)
        && (rv & 1) != 0
}

/// Hand control to the updater image: set MSP/VTOR and branch to its reset
/// vector. Called before `pac::Peripherals::take()` so the updater can take
/// the PAC cleanly.
unsafe fn jump_to_bootloader() -> ! {
    unsafe {
        let sp = core::ptr::read_volatile(BOOT_BASE as *const u32);
        let rv = core::ptr::read_volatile((BOOT_BASE + 4) as *const u32);
        cortex_m::interrupt::disable();
        core::ptr::write_volatile(0xE000_ED08 as *mut u32, BOOT_BASE as u32); // VTOR
        core::arch::asm!(
            "msr msp, {sp}",
            "bx {rv}",
            sp = in(reg) sp,
            rv = in(reg) rv,
            options(noreturn)
        );
    }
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

    /// Alternate-function open-drain output at 50 MHz — a timer output that
    /// must be able to *release* the line. The PA9 LED needs hi-Z for "off",
    /// which push-pull cannot provide, and in this mode the timer's high
    /// level turns into hi-Z while its low level lights the green LED.
    fn output_af_open_drain(&self) {
        self.set_cnf_mode(0b1011); // CNF=10 (AF OD), MODE=11 (50 MHz)
    }
}

// Target-side nets --------------------------------------------------------
const PIN_SWCLK: RawPin = RawPin::new(GPIOB_BASE, 13); // PB13 → T_SWCLK
const PIN_SWCLK_SPARE: RawPin = RawPin::new(GPIOA_BASE, 5); // PA5 → T_SWCLK, held hi-Z
const PIN_SWDIO_DRIVE: RawPin = RawPin::new(GPIOB_BASE, 14); // PB14 → T_SWDIO (drive)
const PIN_SENSE: RawPin = RawPin::new(GPIOB_BASE, 12); // PB12 ← T_SWDIO via R8
const PIN_NRESET: RawPin = RawPin::new(GPIOB_BASE, 0); // PB0 → /RST (open drain)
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
static mut UART_RX_CONSUMER: Option<Consumer<'static, u8>> = None;

/// Staging ring between the RX ISR and the CDC IN endpoint: bytes that
/// arrive while the endpoint is NAKing wait here instead of being dropped.
const PENDING_IN_CAP: usize = 64;
static mut PENDING_IN: Queue<u8, PENDING_IN_CAP> = Queue::new();

/// Type-erased pointer to the CDC `SerialPort`, so the DAP yield callback
/// can pump the bridge from inside a long transfer (same raw-pointer
/// pattern as `USB_DAP_PTR`; both are only ever used from thread context).
static mut USB_SERIAL_PTR: *mut () = core::ptr::null_mut();

/// Target→host CDC statistics, reported by `!programmer diag`.
static CDC_WRITES: AtomicU32 = AtomicU32::new(0);
static CDC_BLOCKED: AtomicU32 = AtomicU32::new(0);
/// Main-loop passes per second, reported by `!programmer diag`.
static LOOP_RATE_HZ: AtomicU32 = AtomicU32::new(0);

/// Green (COM) LED brightness as a percentage of the old full-on level.
/// Changed live with `!!led [0-100]`; the red activity blip is always
/// full brightness so it stays visible.
static LED_GREEN_PERCENT: AtomicU8 = AtomicU8::new(40);

/// How the PA9 LED net is driven at any moment: hi-Z = off, low = green
/// (COM), high = red (CON / USB activity). Green dimming comes from the
/// TIM1_CH2 open-drain PWM, red from a plain push-pull high.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LedMode {
    Off,
    Green,
    Red,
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

/// Push target→host bytes into the CDC IN endpoint as soon as the endpoint
/// will take them.
///
/// Runs from the main loop *and* from the DAP yield callback (both in thread
/// context, never nested), so the bridge keeps flowing even while a long
/// bit-banged transfer holds the loop. stm32-usbd's `write` arms the IN
/// endpoint immediately — no `poll` is needed for the packet to go out on
/// the host's next IN token — so one call can push several packets back to
/// back until the endpoint NAKs.
fn uart_to_usb_pump() {
    unsafe {
        let serial_ptr = USB_SERIAL_PTR as *mut SerialPort<'static, UsbBusType>;
        let consumer_slot = &mut *addr_of_mut!(UART_RX_CONSUMER);
        let (Some(serial), Some(consumer)) = (serial_ptr.as_mut(), consumer_slot.as_mut()) else {
            return;
        };
        let pending_in = &mut *addr_of_mut!(PENDING_IN);

        if !serial.dtr() {
            // Port closed: drain so the rings can't stall (host is gone).
            while consumer.dequeue().is_some() {}
            while pending_in.dequeue().is_some() {}
            return;
        }

        // IRQ queue → staging ring.
        while pending_in.len() < pending_in.capacity() {
            match consumer.dequeue() {
                Some(byte) => {
                    pending_in.enqueue(byte).ok();
                }
                None => break,
            }
        }

        // Staging ring → USB. Loop so a burst (say, a line that arrived
        // during a DAP transfer) goes out in one pass instead of one
        // 64-byte packet per pass.
        let mut chunk = [0u8; 64];
        loop {
            let n = pending_in.len().min(chunk.len());
            if n == 0 {
                break;
            }
            for (slot, byte) in chunk.iter_mut().zip(pending_in.iter()) {
                *slot = *byte;
            }
            match serial.write(&chunk[..n]) {
                Ok(written) if written > 0 => {
                    CDC_WRITES.fetch_add(1, Ordering::Relaxed);
                    // Dequeue exactly what the endpoint accepted.
                    for _ in 0..written {
                        pending_in.dequeue();
                    }
                }
                _ => {
                    // Endpoint/write buffer full — retry on the next pump.
                    CDC_BLOCKED.fetch_add(1, Ordering::Relaxed);
                    break;
                }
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

    // `!!led [0-100]` sets how brightly the green (COM) LED burns while the
    // port is idle: 0 turns it off, 100 restores the original full-on level.
    // With no argument it just reports the current setting.
    if cmd == "!!led" || cmd.starts_with("!!led ") {
        let arg = cmd["!!led".len()..].trim();
        if let Ok(percent) = arg.parse::<u16>() {
            LED_GREEN_PERCENT.store(percent.min(100) as u8, Ordering::Relaxed);
        }
        let percent = LED_GREEN_PERCENT.load(Ordering::Relaxed);
        let mut msg = heapless::String::<64>::new();
        core::write!(
            msg,
            "[led] green brightness: {}% (0 = off, 100 = full)\r\n",
            percent
        )
        .ok();
        let _ = usb_serial.write(msg.as_bytes());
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
        "update" | "UPDATE" | "Update" => "update",
        _ => first_arg,
    };
    let mut response = heapless::String::<512>::new();

    match first_arg {
        "help" | "" => {
            core::write!(
                response,
                "Available commands:\r\n\
                  !programmer help        - Show this help\r\n\
                  !programmer update      - Reboot into USB drag-and-drop updater\r\n\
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
                  !!led [0-100]           - Set green (COM) LED brightness\r\n"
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
                  (sense=1 means target is pulling SWDIO high)\r\n",
                sense as u8,
                drive as u8,
                clk as u8,
                nrst as u8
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
            // UART bridge health: if the queues sit at 0 while data lags,
            // the firmware is draining instantly and the delay is on the
            // host side; if they hold bytes, the pump is the bottleneck.
            core::write!(
                response,
                "Bridge:\r\n\
                  Loop rate:   {} Hz\r\n\
                  UART RX q:   {} / {} bytes\r\n\
                  Staged IN:   {} / {} bytes\r\n\
                  CDC writes:  {}\r\n\
                  CDC blocked: {}\r\n",
                LOOP_RATE_HZ.load(Ordering::Relaxed),
                unsafe { (*addr_of!(UART_RX_QUEUE)).len() },
                UART_RX_CAP,
                unsafe { (*addr_of!(PENDING_IN)).len() },
                PENDING_IN_CAP,
                CDC_WRITES.load(Ordering::Relaxed),
                CDC_BLOCKED.load(Ordering::Relaxed)
            )
            .ok();
        }
        "update" => {
            core::write!(response, "[update] rebooting into USB updater\r\n").ok();
            UPDATE_REQUESTED.store(true, Ordering::Relaxed);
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
    // `!programmer update` leaves a magic in the backup domain and resets.
    // Handle the handoff before `Peripherals::take()` (so the updater can
    // take the PAC cleanly) and before the IWDG is started (so the updater
    // inherits a quiet, reset-state MCU).
    unsafe {
        backup_domain_enable();
        if bkp_magic() == BKP_MAGIC {
            if bootloader_is_valid() {
                jump_to_bootloader();
            }
            // No usable updater image: clear the request and boot normally.
            bkp_set(0);
        }
    }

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

    // PA9 = TIM1_CH2: the COM/CON LED pair is tri-state, so green is dimmed
    // with an *open-drain* PWM — the timer pulls the net low for the lit
    // fraction of each period and releases it (hi-Z) the rest, which lights
    // only the green LED and only in proportion to the duty. The pin goes to
    // AF open drain while the timer is still off (output released, LED dark)
    // and stays that way; the LED state machine only swaps the CNF nibble
    // between AF open drain (green), push-pull high (red) and floating (off).
    let mut afio = dp.AFIO.constrain(&mut rcc);
    let led_timer_pin = gpioa.pa9.into_alternate_open_drain(&mut gpioa.crh);
    let mut led_pwm =
        Timer::new(dp.TIM1, &mut rcc).pwm_hz(led_timer_pin, &mut afio.mapr, 20_000.Hz());
    // PWM mode 1 with the default active-high polarity drives the pin high
    // while CNT < CCR; high in open drain = hi-Z = dark, so CCR = ARR is a
    // fully released (off) starting duty.
    let led_max_duty = led_pwm.get_max_duty();
    led_pwm.set_duty(TimerChannel::C2, led_max_duty);
    led_pwm.enable(TimerChannel::C2);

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
    let (mut uart_tx, uart_rx) = uart.split();

    unsafe {
        addr_of_mut!(UART_RX).write(Some(uart_rx));
        let (producer, consumer) = (&mut *addr_of_mut!(UART_RX_QUEUE)).split();
        addr_of_mut!(UART_RX_PRODUCER).write(Some(producer));
        addr_of_mut!(UART_RX_CONSUMER).write(Some(consumer));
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
        // Same erasure for the CDC port, so the DAP yield callback can pump
        // UART data while a long transfer holds the main loop.
        USB_SERIAL_PTR = &mut usb_serial as *mut _ as *mut ();
    }

    // Attach to the host now that the USB stack is built: closing Q1 pulls
    // D+ up through R13 and the host sees a fresh device.
    asm::delay(SYSCLK_HZ / 100); // ~10 ms of silence so the host re-enumerates
    PIN_USB_CONNECT.write(true);

    // Free-running 1 ms tick for the `!programmer diag` loop-rate readout.
    // Neither cortex-m-rt nor this HAL config uses SysTick, so it's free.
    let mut syst = cortex_m::Peripherals::take().unwrap().SYST;
    syst.set_clock_source(cortex_m::peripheral::syst::SystClkSource::Core);
    syst.set_reload((SYSCLK_HZ / 1000) - 1); // 1 ms at 72 MHz
    syst.clear_current();
    syst.enable_counter();

    // Line coding the UART is currently set to. Starts as the firmware
    // default (9600 8N1) which matches usbd-serial's default line coding, so
    // no reconfigure happens until the host actually asks for something else.
    let mut lc_key_last: (u32, u8, u8, u8) = (DEFAULT_BAUD, 8, 0, 0);
    let mut tx_backlog: Queue<u8, 256> = Queue::new();
    // Staged [DAP]/[SWD] log bytes the CDC IN endpoint would not accept
    // this pass; holding them (instead of dropping) keeps lines intact.
    let mut log_stage = [0u8; 128];
    let mut log_stage_len = 0usize;
    let mut led_mode = LedMode::Off;
    let mut led_percent_last = 0u8; // differs from the default: first pass applies it
    let mut loop_passes: u32 = 0;
    let mut activity = 0u32;
    let mut read_buf = [0u8; 64];

    // Debug command parser state for !programmer commands on CDC-ACM
    let mut debug_cmd_buf = [0u8; 64];
    let mut debug_cmd_len = 0usize;

    loop {
        // 0. Watchdog: any wedge (panic, runaway retry loop, stuck ISR)
        //    stops this feed and resets the board within ~1 s.
        watchdog_feed();

        // 0b. Loop-rate bookkeeping for `!programmer diag` (SysTick wraps
        //     once per millisecond and reading it clears the flag).
        loop_passes = loop_passes.wrapping_add(1);
        if syst.has_wrapped() {
            LOOP_RATE_HZ.store(loop_passes.saturating_mul(1000), Ordering::Relaxed);
            loop_passes = 0;
        }

        // 1. USB service: control transfers, endpoint events, class callbacks
        //    (CmsisDap's OUT data is collected here).
        let bus_activity = usb_dev.poll(&mut [&mut usb_serial, &mut usb_dap]);

        // 2. Target → host, straight after the USB poll and ahead of any DAP
        //    work: whatever the ISR captured goes to the CDC endpoint before
        //    a long command can hold the loop. (The same pump runs from the
        //    DAP yield callback, so it also flows *during* a TransferBlock.)
        uart_to_usb_pump();

        // 3. Execute at most one pending CMSIS-DAP command. (The USB stack is
        //    not polled for the duration of the transfer; the USART interrupt
        //    keeps running and step 2 keeps forwarding meanwhile.)
        usb_dap.process().ok();

        // 3b. If a long TransferBlock requested a USB poll, service the USB stack
        //     to prevent host timeouts/NAKs during large flash operations.
        if USB_POLL_REQUESTED.load(Ordering::Relaxed) {
            USB_POLL_REQUESTED.store(false, Ordering::Relaxed);
            usb_dev.poll(&mut [&mut usb_serial, &mut usb_dap]);
        }

        // 3c. Drain the [DAP]/[SWD] log onto the CDC port — only when the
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

        // 4. Host → target: read CDC-ACM once, then route each byte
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
                        // Normal UART bridge traffic.
                        tx_backlog.enqueue(byte).ok();
                    }
                }
            }
        }

        // 4b. `!programmer update`: flush the reply, detach USB, leave the
        //     backup-domain magic and reset. main()'s early check then hands
        //     the MCU to the updater image.
        if UPDATE_REQUESTED.load(Ordering::Relaxed) {
            for _ in 0..50 {
                watchdog_feed();
                usb_dev.poll(&mut [&mut usb_serial, &mut usb_dap]);
                asm::delay(SYSCLK_HZ / 1000); // ~1 ms
            }
            PIN_USB_CONNECT.write(false);
            asm::delay(SYSCLK_HZ / 100); // ~10 ms detached
            unsafe {
                backup_domain_enable();
                bkp_set(BKP_MAGIC);
            }
            cortex_m::peripheral::SCB::sys_reset();
        }

        while let Some(&byte) = tx_backlog.peek() {
            match uart_tx.write_u8(byte) {
                Ok(()) => {
                    tx_backlog.dequeue();
                }
                Err(NbError::WouldBlock) => break,
                Err(NbError::Other(_)) => {
                    tx_backlog.dequeue(); // framing/overrun: drop the byte
                }
            }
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
                if applied {
                    lc_key_last = lc_key;
                }
                // else: TX still busy — retry next loop with the RX parked again.
            }
        }

        // 6. LED: hi-Z (off) until the device configures, dimmed green
        //    (COM) at idle, red while USB traffic is in flight. Only the
        //    transitions touch the pin; the green level is TIM1_CH2 in AF
        //    open drain, where "high" means hi-Z and the low fraction of
        //    each PWM period is what actually lights the LED.
        if bus_activity {
            activity = 30_000;
        }
        let want_mode = if usb_dev.state() != UsbDeviceState::Configured {
            LedMode::Off
        } else if activity > 0 {
            LedMode::Red
        } else {
            LedMode::Green
        };
        activity = activity.saturating_sub(1);

        // Recompute the green duty only when `!!led` changed the percentage.
        let percent = LED_GREEN_PERCENT.load(Ordering::Relaxed).min(100);
        if percent != led_percent_last {
            // Open drain: the net is pulled low for (100 - percent) % of
            // each period and released (hi-Z) the rest, so that fraction
            // is what lights the green LED. PWM mode 1 drives the pin high
            // (released) while CNT < CCR, hence the inversion.
            let duty = (led_max_duty as u32 * (100 - percent as u32) / 100) as u16;
            led_pwm.set_duty(TimerChannel::C2, duty);
            led_percent_last = percent;
        }

        if want_mode != led_mode {
            match want_mode {
                LedMode::Off => PIN_LED.input_floating(),
                LedMode::Red => PIN_LED.output_push_pull(true),
                LedMode::Green => PIN_LED.output_af_open_drain(),
            }
            led_mode = want_mode;
        }
    }
}
