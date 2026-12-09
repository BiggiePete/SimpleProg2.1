//! ssp21_bl — USB drag-and-drop updater for the SSP2.1.
//!
//! Lives in the top 16 KB of flash (0x0800_C000) and is entered by the app's
//! `!programmer update` handoff. It enumerates as a small USB Mass Storage
//! device with a FAT12 volume; the host copies `ssp21_rfw.bin` onto the drive,
//! the file's FAT chain is mapped linearly to flash from 0x0800_0000, and the
//! bootloader resets into the new app.
//!
//! The app is linked for 48 KB, so the virtual disk is 96 sectors of 512 B.
//! Four sectors are FAT metadata (boot, two FATs, root dir); the remaining 92
//! data sectors can hold 47,104 B of firmware.

#![no_std]
#![no_main]

use core::cmp::min;
use core::ptr::{addr_of_mut, read_volatile};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use cortex_m::asm;
use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::entry;
use stm32f1xx_hal::flash::{FlashExt, FlashSize, FlashWriter, SectorSize};
use stm32f1xx_hal::pac;
use stm32f1xx_hal::prelude::*;
use stm32f1xx_hal::rcc;
use stm32f1xx_hal::usb::{Peripheral as UsbPeripheral, UsbBus, UsbBusType};
use usb_device::LangID;
use usb_device::class_prelude::UsbBusAllocator;
use usb_device::device::{StringDescriptors, UsbDeviceBuilder, UsbDeviceState, UsbVidPid};
use usbd_storage::subclass::Command;
use usbd_storage::subclass::scsi::{Scsi, ScsiCommand};
use usbd_storage::transport::TransportError;
use usbd_storage::transport::bbb::{BulkOnly, BulkOnlyError};

// ---------------------------------------------------------------------------
// Board / updater layout
// ---------------------------------------------------------------------------

const SYSCLK_HZ: u32 = 72_000_000;
const USB_PACKET_SIZE: u16 = 64;
const MAX_LUN: u8 = 0;

/// GPIOA raw access for PA15, which starts as a JTAG `Debugger` pin and has
/// no safe HAL output constructor.
const GPIOA_BASE: usize = 0x4001_0800;

/// App region: 0x0800_0000 .. 0x0800_BFFF (44 KB). The updater's FAT
/// metadata occupies 2 KB of the virtual disk, so the largest app image it
/// can write is 42 KB; the app's linker limit matches that.
const APP_BASE: u32 = 0x0800_0000;
const APP_REGION_SIZE: usize = 44 * 1024;
const APP_SIZE: usize = 42 * 1024;
const APP_PAGES: usize = APP_SIZE / 1024;

const BLOCK_SIZE: u32 = 512;
const BLOCKS: u32 = (APP_REGION_SIZE as u32) / BLOCK_SIZE; // 88

/// Boot sector (0), FAT #1 (1), FAT #2 (2), root directory (3).
const DATA_START: u32 = 4;
const META_SIZE: usize = (DATA_START as usize) * (BLOCK_SIZE as usize);
const ROOT_OFFSET: usize = 3 * (BLOCK_SIZE as usize);
const FAT1_OFFSET: usize = BLOCK_SIZE as usize;

/// Backup-domain magic shared with the app (`src/main.rs`). The updater only
/// needs to clear it; the value is kept here as documentation.
const BKP_DR1: usize = 0x4000_6C04;
const RCC_APB1ENR: usize = 0x4002_101C;
const PWR_CR: usize = 0x4000_7000;

/// RM0008 RCC_CSR: clear the reset flags so the app does not think the
/// previous run tripped the IWDG.
const RCC_CSR: usize = 0x4002_1024;
const RCC_CSR_RMVF: u32 = 1 << 24;

/// The updater's own vector table is at 0x0800_B000; set VTOR before anything
/// can take an interrupt.
const BOOT_BASE: usize = 0x0800_B000;

// ---------------------------------------------------------------------------
// Static state
// ---------------------------------------------------------------------------

type Storage<'alloc> = Scsi<BulkOnly<'alloc, UsbBusType, &'static mut [u8]>>;

struct State {
    storage_offset: usize,
    cur_lba: u32,
    cur_len: u16,
    sense_key: Option<u8>,
    sense_key_code: Option<u8>,
    sense_qualifier: Option<u8>,
}

impl State {
    const fn new() -> Self {
        Self {
            storage_offset: 0,
            cur_lba: u32::MAX,
            cur_len: 0,
            sense_key: None,
            sense_key_code: None,
            sense_qualifier: None,
        }
    }

    fn reset(&mut self) {
        *self = Self::new();
    }

    fn reset_sense(&mut self) {
        self.sense_key = None;
        self.sense_key_code = None;
        self.sense_qualifier = None;
    }

    fn reset_transfer(&mut self) {
        self.storage_offset = 0;
        self.cur_lba = u32::MAX;
        self.cur_len = 0;
    }

    fn begin(&mut self, lba: u32, len: u16) {
        if self.cur_lba != lba || self.cur_len != len {
            self.storage_offset = 0;
            self.cur_lba = lba;
            self.cur_len = len;
        }
    }
}

static mut STATE: State = State::new();

/// First four sectors of the virtual FAT12 volume.
static mut META: [u8; META_SIZE] = [0; META_SIZE];

/// Transport buffer owned by the SCSI class (must fit one sector).
static mut USB_BUF: [u8; BLOCK_SIZE as usize] = [0; BLOCK_SIZE as usize];

/// One sector being assembled for a read or write.
static mut SECTOR_BUF: [u8; BLOCK_SIZE as usize] = [0; BLOCK_SIZE as usize];

/// 1 KB flash-page cache: erasing a page and rewriting both halves makes
/// out-of-order writes and host retries safe.
static mut PAGE_CACHE: [u8; 1024] = [0xFF; 1024];
static mut PAGE_CACHE_INDEX: usize = usize::MAX;
static mut PAGE_WRITTEN: [bool; APP_PAGES] = [false; APP_PAGES];

static ANY_DATA_WRITTEN: AtomicBool = AtomicBool::new(false);
static RESET_REQUESTED: AtomicBool = AtomicBool::new(false);
static APP_INVALID: AtomicBool = AtomicBool::new(false);
static NOW_MS: AtomicU32 = AtomicU32::new(0);
static LAST_WRITE_MS: AtomicU32 = AtomicU32::new(0);

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // Solid red: updater firmware panicked.
    unsafe { core::ptr::write_volatile(0x4001_0810 as *mut u32, 1 << 9) };
    loop {
        asm::nop();
    }
}

// ---------------------------------------------------------------------------
// FAT12 metadata + flash mapping
// ---------------------------------------------------------------------------

fn init_meta() {
    let meta = unsafe { &mut *addr_of_mut!(META) };
    meta.fill(0);

    let bs = &mut meta[..512];
    bs[0] = 0xEB;
    bs[1] = 0x3C;
    bs[2] = 0x90;
    bs[3..11].copy_from_slice(b"MSWIN4.1");

    bs[11..13].copy_from_slice(&512u16.to_le_bytes()); // bytes/sector
    bs[13] = 1; // sectors/cluster
    bs[14..16].copy_from_slice(&1u16.to_le_bytes()); // reserved sectors
    bs[16] = 2; // number of FATs
    bs[17..19].copy_from_slice(&16u16.to_le_bytes()); // root entries
    bs[19..21].copy_from_slice(&(BLOCKS as u16).to_le_bytes()); // total sectors
    bs[21] = 0xF8; // media
    bs[22..24].copy_from_slice(&1u16.to_le_bytes()); // FAT size (sectors)
    bs[24..26].copy_from_slice(&32u16.to_le_bytes()); // sectors/track
    bs[26..28].copy_from_slice(&64u16.to_le_bytes()); // heads
    bs[28..32].copy_from_slice(&0u32.to_le_bytes()); // hidden sectors
    bs[32..36].copy_from_slice(&0u32.to_le_bytes()); // total sectors (32-bit)
    bs[36] = 0x80; // drive number
    bs[38] = 0x29; // extended boot signature
    bs[39..43].copy_from_slice(&0x5353_5032u32.to_le_bytes()); // volume id
    bs[43..54].copy_from_slice(b"SSP2.1UPD ");
    bs[54..62].copy_from_slice(b"FAT12   ");
    bs[510] = 0x55;
    bs[511] = 0xAA;

    // FAT[0] = 0xFF8 (media + reserved), FAT[1] = 0xFFF (end of chain).
    for fat in [FAT1_OFFSET, FAT1_OFFSET + 512] {
        meta[fat] = 0xF8;
        meta[fat + 1] = 0xFF;
        meta[fat + 2] = 0xFF;
    }
}

/// Read a FAT12 entry from the first FAT copy.
fn fat12_entry(meta: &[u8], cluster: u16) -> u16 {
    let c = cluster as usize;
    let off = FAT1_OFFSET + c + (c / 2);
    if off + 1 >= FAT1_OFFSET + 512 {
        return 0x0FFF;
    }
    let b0 = meta[off] as u16;
    let b1 = meta[off + 1] as u16;
    if c & 1 == 0 {
        b0 | ((b1 & 0x0F) << 8)
    } else {
        (b0 >> 4) | (b1 << 4)
    }
}

/// Find the most recently created regular `.BIN` file in the root directory.
/// Choosing the last entry lets the user retry with a differently named file
/// after a failed image validation.
fn find_bin_file(meta: &[u8]) -> Option<(u16, u32)> {
    let root = &meta[ROOT_OFFSET..ROOT_OFFSET + 512];
    let mut found = None;
    for entry in root.as_chunks::<32>().0 {
        if entry[0] == 0x00 {
            break;
        }
        if entry[0] == 0xE5 {
            continue;
        }
        let attr = entry[11];
        // 0x0F = long filename; 0x08 = volume label; 0x10 = directory.
        if attr & 0x3F == 0x0F || attr & 0x18 != 0 {
            continue;
        }
        if !entry[8..11].eq_ignore_ascii_case(b"BIN") {
            continue;
        }
        let first = u16::from_le_bytes([entry[26], entry[27]]);
        let size = u32::from_le_bytes([entry[28], entry[29], entry[30], entry[31]]);
        if first >= 2 {
            found = Some((first, size));
        }
    }
    found
}

/// Map a data-region cluster to a file offset in the app image. The first
/// cluster of the file is flash offset 0, regardless of where the host placed
/// the chain on the virtual disk.
fn cluster_to_file_offset(meta: &[u8], target: u16) -> Option<u32> {
    let Some((first, _size)) = find_bin_file(meta) else {
        // Some hosts create the directory entry after the data. With an empty
        // volume the data clusters start at 2, so fall back to the raw layout.
        return Some((target as u32 - 2) * 512);
    };

    let mut cluster = first;
    let mut index: u32 = 0;

    while index < 1024 {
        if cluster == target {
            return Some(index * 512);
        }
        if !(2..0x0FF8).contains(&cluster) {
            return None;
        }
        let next = fat12_entry(meta, cluster);
        if !(2..0x0FF8).contains(&next) {
            return None;
        }
        cluster = next;
        index += 1;
    }
    None
}

fn read_flash_into(offset: u32, out: &mut [u8]) {
    let src = (APP_BASE + offset) as *const u8;
    unsafe {
        core::ptr::copy_nonoverlapping(src, out.as_mut_ptr(), out.len());
    }
}

fn fill_sector(meta: &[u8], lba: u32, out: &mut [u8; BLOCK_SIZE as usize]) {
    if lba < DATA_START {
        let start = lba as usize * 512;
        out.copy_from_slice(&meta[start..start + 512]);
        return;
    }

    let cluster = (lba - DATA_START) as u16 + 2;
    if let Some(offset) = cluster_to_file_offset(meta, cluster) {
        read_flash_into(offset, out);
    } else {
        out.fill(0xFF);
    }
}

/// Program one 512-byte file sector. The 1 KB page is erased and rewritten
/// from a cache, so writing the two halves in either order (or twice) is safe.
fn write_flash_page(flash: &mut FlashWriter<'_>, offset: u32, data: &[u8]) -> bool {
    let page = (offset / 1024) as usize;
    let half = (offset % 1024) as usize;
    if page >= APP_PAGES || half + 512 > 1024 || data.len() < 512 {
        return false;
    }

    let cache = unsafe { &mut *addr_of_mut!(PAGE_CACHE) };
    let cache_index = unsafe { &mut *addr_of_mut!(PAGE_CACHE_INDEX) };
    let written = unsafe { &mut *addr_of_mut!(PAGE_WRITTEN) };

    if *cache_index != page {
        if written[page] {
            match flash.read((page * 1024) as u32, 1024) {
                Ok(src) => cache.copy_from_slice(src),
                Err(_) => return false,
            }
        } else {
            cache.fill(0xFF);
        }
        *cache_index = page;
    }

    cache[half..half + 512].copy_from_slice(&data[..512]);

    if flash.erase((page * 1024) as u32, 1024).is_err() {
        return false;
    }
    if flash.write((page * 1024) as u32, cache).is_err() {
        return false;
    }

    written[page] = true;
    true
}

/// Handle a completed 512-byte write sector.
fn process_write_sector(
    flash: &mut FlashWriter<'_>,
    meta: &mut [u8],
    lba: u32,
    data: &[u8],
) -> bool {
    let now = NOW_MS.load(Ordering::Relaxed);
    LAST_WRITE_MS.store(now, Ordering::Relaxed);

    if lba == 0 {
        // Keep the boot sector/geometry under our control.
        return true;
    }

    if lba < DATA_START {
        let start = lba as usize * 512;
        meta[start..start + 512].copy_from_slice(&data[..512]);
        return true;
    }

    let cluster = (lba - DATA_START) as u16 + 2;
    let Some(offset) = cluster_to_file_offset(meta, cluster) else {
        return true;
    };

    if write_flash_page(flash, offset, data) {
        ANY_DATA_WRITTEN.store(true, Ordering::Relaxed);
        true
    } else {
        false
    }
}

// ---------------------------------------------------------------------------
// SCSI command handling
// ---------------------------------------------------------------------------

fn lba_range_valid(lba: u32, len: u16) -> bool {
    lba as u64 + len as u64 <= BLOCKS as u64
}

fn process_command<'cmd, 'alloc>(
    mut command: Command<'cmd, ScsiCommand, Storage<'alloc>>,
    flash: &mut FlashWriter<'_>,
) -> Result<(), TransportError<BulkOnlyError>> {
    let state = unsafe { &mut *addr_of_mut!(STATE) };
    let meta = unsafe { &mut *addr_of_mut!(META) };
    let sector = unsafe { &mut *addr_of_mut!(SECTOR_BUF) };

    // Any non-data command aborts/ends a previous transfer as far as this
    // simple updater is concerned. (The BOT is half-duplex, so the host will
    // not interleave commands inside a Read/Write.)
    match command.kind {
        ScsiCommand::Read { .. } | ScsiCommand::Write { .. } => {}
        _ => state.reset_transfer(),
    }

    match command.kind {
        ScsiCommand::TestUnitReady => {
            command.pass(0);
        }
        ScsiCommand::Inquiry { alloc_len, .. } => {
            let data = [
                0x00, // peripheral qualifier, device type: direct access block device
                0x80, // removable
                0x04, // SPC-2 compliance
                0x02, // NormACA, HiSu, response data format
                0x20, // additional length (36 - 4)
                0x00, 0x00, 0x00, // reserved
                b's', b'u', b'p', b'e', b'r', b'S', b'i', b'm', // 8-byte vendor
                b'S', b'S', b'P', b'2', b'.', b'1', b' ', b'U', // 16-byte product
                b'P', b'D', b'A', b'T', b'E', b'R', b' ', b' ', b'1', b'.', b'0',
                b' ', // revision
            ];
            let n = min(data.len(), alloc_len as usize);
            command.try_write_data_all(&data[..n])?;
            command.pass(n as u32);
        }
        ScsiCommand::RequestSense { alloc_len, .. } => {
            let data = [
                0x70, // current error, response code
                0x00, // obsolete
                state.sense_key.unwrap_or(0),
                0x00,
                0x00,
                0x00,
                0x00, // information
                0x0A, // additional sense length
                0x00,
                0x00,
                0x00,
                0x00, // command-specific information
                state.sense_key_code.unwrap_or(0),
                state.sense_qualifier.unwrap_or(0),
                0x00,
                0x00,
                0x00,
                0x00,
            ];
            let n = min(data.len(), alloc_len as usize);
            command.try_write_data_all(&data[..n])?;
            state.reset_sense();
            command.pass(n as u32);
        }
        ScsiCommand::ReadCapacity10 => {
            let mut data = [0u8; 8];
            data[0..4].copy_from_slice(&(BLOCKS - 1).to_be_bytes());
            data[4..8].copy_from_slice(&BLOCK_SIZE.to_be_bytes());
            command.try_write_data_all(&data)?;
            command.pass(data.len() as u32);
        }
        ScsiCommand::ReadCapacity16 { alloc_len } => {
            let mut data = [0u8; 16];
            data[0..8].copy_from_slice(&((BLOCKS - 1) as u64).to_be_bytes());
            data[8..12].copy_from_slice(&BLOCK_SIZE.to_be_bytes());
            let n = min(data.len(), alloc_len as usize);
            command.try_write_data_all(&data[..n])?;
            command.pass(n as u32);
        }
        ScsiCommand::ReadFormatCapacities { alloc_len } => {
            let mut data = [0u8; 12];
            data[0..4].copy_from_slice(&[0x00, 0x00, 0x00, 0x08]);
            data[4..8].copy_from_slice(&BLOCKS.to_be_bytes());
            data[8] = 0x02; // formatted media
            data[9..12].copy_from_slice(&BLOCK_SIZE.to_be_bytes()[1..4]);
            let n = min(data.len(), alloc_len as usize);
            command.try_write_data_all(&data[..n])?;
            command.pass(n as u32);
        }
        ScsiCommand::ModeSense6 { alloc_len, .. } => {
            let data = [
                0x03, // mode data length
                0x00, // medium type
                0x00, // not write protected
                0x00, // no block descriptors
            ];
            let n = min(data.len(), alloc_len as usize);
            command.try_write_data_all(&data[..n])?;
            command.pass(n as u32);
        }
        ScsiCommand::ModeSense10 { alloc_len, .. } => {
            let data = [0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00];
            let n = min(data.len(), alloc_len as usize);
            command.try_write_data_all(&data[..n])?;
            command.pass(n as u32);
        }
        ScsiCommand::Read { lba, len } => {
            if !lba_range_valid(lba, len) {
                state.sense_key = Some(0x05); // illegal request
                state.sense_key_code = Some(0x21); // LBA out of range
                state.sense_qualifier = Some(0x00);
                command.fail(0);
                return Ok(());
            }

            state.begin(lba, len);
            let total = len as usize * 512;

            if state.storage_offset >= total {
                command.pass(state.storage_offset as u32);
                state.storage_offset = 0;
                state.cur_lba = u32::MAX;
                state.cur_len = 0;
                return Ok(());
            }

            let current_lba = lba + (state.storage_offset / 512) as u32;
            let off = state.storage_offset % 512;
            fill_sector(meta, current_lba, sector);

            let n = command.write_data(&sector[off..])?;
            state.storage_offset += n;
        }
        ScsiCommand::Write { lba, len } => {
            if !lba_range_valid(lba, len) {
                state.sense_key = Some(0x05);
                state.sense_key_code = Some(0x21);
                state.sense_qualifier = Some(0x00);
                command.fail(0);
                return Ok(());
            }

            state.begin(lba, len);
            let total = len as usize * 512;

            if state.storage_offset >= total {
                command.pass(state.storage_offset as u32);
                state.storage_offset = 0;
                state.cur_lba = u32::MAX;
                state.cur_len = 0;
                return Ok(());
            }

            let off = state.storage_offset % 512;
            let n = command.read_data(&mut sector[off..])?;
            state.storage_offset += n;

            if state.storage_offset > 0 && state.storage_offset % 512 == 0 {
                let current_lba = lba + (state.storage_offset / 512 - 1) as u32;
                if !process_write_sector(flash, meta, current_lba, sector) {
                    state.storage_offset = 0;
                    state.cur_lba = u32::MAX;
                    state.cur_len = 0;
                    state.sense_key = Some(0x03); // medium error
                    state.sense_key_code = Some(0x0C);
                    state.sense_qualifier = Some(0x00);
                    command.fail(0);
                }
            }
        }
        // SYNCHRONIZE CACHE (0x35) and START STOP UNIT (0x1B): the host is
        // closing/ejecting the volume. Treat either as "image complete".
        ScsiCommand::Unknown { cmd: 0x35 } | ScsiCommand::Unknown { cmd: 0x1B } => {
            if ANY_DATA_WRITTEN.load(Ordering::Relaxed) {
                RESET_REQUESTED.store(true, Ordering::Relaxed);
            }
            command.pass(0);
        }
        // PREVENT ALLOW MEDIUM REMOVAL (0x1E), VERIFY (0x2F): harmless.
        ScsiCommand::Unknown { cmd: 0x1E } | ScsiCommand::Unknown { cmd: 0x2F } => {
            command.pass(0);
        }
        ScsiCommand::Unknown { cmd } => {
            state.sense_key = Some(0x05);
            state.sense_key_code = Some(0x20); // invalid command operation code
            state.sense_qualifier = Some(0x00);
            let _ = cmd;
            command.fail(0);
        }
        _ => {
            state.sense_key = Some(0x05);
            state.sense_key_code = Some(0x20);
            state.sense_qualifier = Some(0x00);
            command.fail(0);
        }
    }

    Ok(())
}

/// Configure PA15 as a push-pull output, initially low (USB detached).
fn pa15_output_low() {
    unsafe {
        // ODR low before switching to output.
        core::ptr::write_volatile((GPIOA_BASE + 0x14) as *mut u32, 1 << 15);
        let crh = (GPIOA_BASE + 0x04) as *mut u32;
        let shift = (15 - 8) * 4;
        let v = core::ptr::read_volatile(crh);
        core::ptr::write_volatile(crh, (v & !(0xF << shift)) | (0b0011 << shift));
    }
}

fn pa15_set(high: bool) {
    unsafe {
        if high {
            core::ptr::write_volatile((GPIOA_BASE + 0x10) as *mut u32, 1 << 15); // BSRR
        } else {
            core::ptr::write_volatile((GPIOA_BASE + 0x14) as *mut u32, 1 << 15); // BRR
        }
    }
}

fn app_is_valid() -> bool {
    let sp = unsafe { read_volatile(APP_BASE as *const u32) };
    let rv = unsafe { read_volatile((APP_BASE + 4) as *const u32) };
    let rv_addr = rv & !1;
    (0x2000_0000..=0x2000_5000).contains(&sp)
        && sp % 8 == 0
        && (APP_BASE..(APP_BASE + APP_SIZE as u32)).contains(&rv_addr)
        && (rv & 1) != 0
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

#[entry]
fn main() -> ! {
    // The updater's vector table is at 0x0800_B000; the app jumped here with
    // VTOR still pointing at its own table.
    unsafe { core::ptr::write_volatile(0xE000_ED08 as *mut u32, BOOT_BASE as u32) };

    // Clear the handoff magic so a reset from here boots the app normally.
    unsafe {
        let apb1enr = RCC_APB1ENR as *mut u32;
        let v = core::ptr::read_volatile(apb1enr);
        core::ptr::write_volatile(apb1enr, v | (1 << 28) | (1 << 27));
        let pwr_cr = PWR_CR as *mut u32;
        core::ptr::write_volatile(pwr_cr, core::ptr::read_volatile(pwr_cr) | (1 << 8));
        core::ptr::write_volatile(BKP_DR1 as *mut u16, 0);
    }

    init_meta();

    let dp = pac::Peripherals::take().unwrap();

    let mut flash_parts = dp.FLASH.constrain();
    let mut rcc = dp.RCC.freeze(
        rcc::Config::hse(8.MHz()).sysclk(72.MHz()).pclk1(36.MHz()),
        &mut flash_parts.acr,
    );
    assert!(rcc.clocks.usbclk_valid());
    let mut flash = flash_parts.writer(SectorSize::Sz1K, FlashSize::Sz64K);

    let mut gpioa = dp.GPIOA.split(&mut rcc);

    // PA9: tri-state LED on the app, plain push-pull here. High = red.
    let mut led = gpioa.pa9.into_push_pull_output(&mut gpioa.crh);
    led.set_high();

    // PA15: USB D+ pull-up switch (RENUM), active high. It starts as a JTAG
    // Debugger pin, so configure it with raw registers.
    pa15_output_low();

    // PA11/PA12: USB D-/D+.
    let usb_bus: UsbBusAllocator<UsbBusType> = UsbBus::new(UsbPeripheral {
        usb: dp.USB,
        pin_dm: gpioa.pa11,
        pin_dp: gpioa.pa12,
    });

    let usb_buf: &'static mut [u8] = unsafe { &mut *addr_of_mut!(USB_BUF) };
    let mut scsi: Storage<'_> = Scsi::new(&usb_bus, USB_PACKET_SIZE, MAX_LUN, usb_buf).unwrap();

    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x6666, 0x4445))
        .device_class(0xEF) // Miscellaneous ...
        .device_sub_class(0x02) // ... Common Class ...
        .device_protocol(0x01) // ... Interface Association Descriptor
        .composite_with_iads()
        .max_packet_size_0(64)
        .unwrap()
        .strings(&[StringDescriptors::new(LangID::EN_US)
            .manufacturer("superSimpleProg")
            .product("SSP2.1 UPDATER")
            .serial_number("SSP21UPD")])
        .unwrap()
        .build();

    // Let the host see a clean attach after the app's detach.
    asm::delay(SYSCLK_HZ / 100); // ~10 ms
    pa15_set(true);

    // 1 ms tick for the "host went idle after writing" timer.
    let cp = cortex_m::Peripherals::take().unwrap();
    let mut syst = cp.SYST;
    syst.set_clock_source(SystClkSource::Core);
    syst.set_reload((SYSCLK_HZ / 1000) - 1);
    syst.clear_current();
    syst.enable_counter();

    let mut ms: u32 = 0;

    loop {
        if syst.has_wrapped() {
            ms = ms.wrapping_add(1);
            NOW_MS.store(ms, Ordering::Relaxed);
        }

        usb_dev.poll(&mut [&mut scsi]);

        if usb_dev.state() == UsbDeviceState::Default {
            let state = unsafe { &mut *addr_of_mut!(STATE) };
            state.reset();
        }

        if scsi
            .poll_command(|cmd| process_command(cmd, &mut flash))
            .is_err()
        {
            // WouldBlock / phase errors are normal while the host retries.
        }

        let idle_done = ANY_DATA_WRITTEN.load(Ordering::Relaxed)
            && ms.wrapping_sub(LAST_WRITE_MS.load(Ordering::Relaxed)) >= 3000;

        if RESET_REQUESTED.load(Ordering::Relaxed) || idle_done {
            if app_is_valid() {
                unsafe {
                    let csr = read_volatile(RCC_CSR as *const u32);
                    core::ptr::write_volatile(RCC_CSR as *mut u32, csr | RCC_CSR_RMVF);
                }
                cortex_m::peripheral::SCB::sys_reset();
            }

            APP_INVALID.store(true, Ordering::Relaxed);
            ANY_DATA_WRITTEN.store(false, Ordering::Relaxed);
            RESET_REQUESTED.store(false, Ordering::Relaxed);
        }

        if APP_INVALID.load(Ordering::Relaxed) {
            // Fast blink: the copied image does not look like an app.
            if (ms / 250) & 1 == 0 {
                led.set_low();
            } else {
                led.set_high();
            }
        } else {
            led.set_high();
        }
    }
}
