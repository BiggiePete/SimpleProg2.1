// Copyright 2026 Kenta Ida
//
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Background diagnostic log for the CMSIS-DAP command stream.
//!
//! The dispatcher and the bit-bang SWD engine append one line per command /
//! per wire transfer into a 16 KiB ring buffer. The firmware's main loop
//! drains it onto a CDC-ACM port (`log_take`), so a serial terminal can
//! watch what the probe is doing in real time with no special command.
//!
//! Properties that matter on a live debug session:
//!
//! * **Line atomicity.** A push either writes a whole line (including CRLF)
//!   or drops it — partial lines are never interleaved, so what the host
//!   sees is always parseable even while a chatty `[SWD]` stream races the
//!   drain.
//! * **Bounded loss.** `LOG_RESERVE` bytes are kept free so a consumer
//!   always finds room to drain; when the ring would overrun anyway the
//!   newest lines are dropped and counted. `log_take` reports the count as
//!   `[log] dropped N lines`, making loss visible instead of silent.
//! * **No allocation, no formatting panics.** Lines are built in a small
//!   stack buffer via `core::fmt`; over-long lines are truncated.

use core::fmt::Write as _;

const LOG_BUF_SIZE: usize = 16 * 1024;
const LOG_MASK: usize = LOG_BUF_SIZE - 1;
/// Bytes kept free at all times so `log_take` can always make progress.
const LOG_RESERVE: usize = 256;
/// Longest line we ever build. The longest current line is the DAP command
/// log at roughly 24 + payload bytes.
const LOG_LINE_MAX: usize = 96;

// The log is written from the command-processing context only (never from an
// interrupt) and read from the main loop between polls, so a plain static
// with unsafe access is sufficient; raw pointers avoid `static_mut_refs`.
static mut LOG_BUF: [u8; LOG_BUF_SIZE] = [0; LOG_BUF_SIZE];
/// Monotonic write index (masked on access).
static mut LOG_HEAD: usize = 0;
/// Monotonic read index (masked on access).
static mut LOG_TAIL: usize = 0;
/// Lines dropped because the ring was full.
static mut LOG_DROPPED: u32 = 0;

/// Spin lock guarding the ring state. Uncontended in firmware (command
/// processing is single-threaded and no interrupt writes to the log); it is
/// required so host-side tests — which run threads in parallel against the
/// same statics — cannot tear the head/tail indices and wedge a drain loop.
static LOG_LOCK: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

struct LogLock;

impl LogLock {
    fn acquire() -> Self {
        while LOG_LOCK
            .compare_exchange_weak(
                false,
                true,
                core::sync::atomic::Ordering::Acquire,
                core::sync::atomic::Ordering::Relaxed,
            )
            .is_err()
        {
            core::hint::spin_loop();
        }
        LogLock
    }
}

impl Drop for LogLock {
    fn drop(&mut self) {
        LOG_LOCK.store(false, core::sync::atomic::Ordering::Release);
    }
}

/// Append one complete line (CRLF included) or drop it whole.
fn push_line(bytes: &[u8]) {
    let _lock = LogLock::acquire();
    unsafe {
        let head = core::ptr::addr_of_mut!(LOG_HEAD);
        let tail = core::ptr::addr_of!(LOG_TAIL);
        let dropped = core::ptr::addr_of_mut!(LOG_DROPPED);
        let used = (*head).wrapping_sub(*tail);
        let free = LOG_BUF_SIZE - used;
        if bytes.len() + 2 + LOG_RESERVE > free {
            *dropped = (*dropped).saturating_add(1);
            return;
        }
        let buf = core::ptr::addr_of_mut!(LOG_BUF);
        for (i, &b) in bytes.iter().enumerate() {
            (*buf)[(*head + i) & LOG_MASK] = b;
        }
        (*buf)[(*head + bytes.len()) & LOG_MASK] = b'\r';
        (*buf)[(*head + bytes.len() + 1) & LOG_MASK] = b'\n';
        *head = (*head).wrapping_add(bytes.len() + 2);
    }
}

/// Fixed-capacity line builder. `core::fmt` without allocation.
struct LogLine {
    buf: [u8; LOG_LINE_MAX],
    len: usize,
}

impl LogLine {
    const fn new() -> Self {
        Self {
            buf: [0; LOG_LINE_MAX],
            len: 0,
        }
    }

    /// Append the built line plus CRLF to the ring, atomically.
    fn emit(&self) {
        push_line(&self.buf[..self.len]);
    }
}

impl core::fmt::Write for LogLine {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        if self.len + bytes.len() > LOG_LINE_MAX {
            // Truncate: better a short line than a swallowed one.
            return Err(core::fmt::Error);
        }
        self.buf[self.len..self.len + bytes.len()].copy_from_slice(bytes);
        self.len += bytes.len();
        Ok(())
    }
}

/// Number of log bytes waiting, including a pending drop report.
pub fn log_pending() -> usize {
    let _lock = LogLock::acquire();
    unsafe {
        let head = core::ptr::addr_of!(LOG_HEAD);
        let tail = core::ptr::addr_of!(LOG_TAIL);
        let dropped = core::ptr::addr_of!(LOG_DROPPED);
        let mut used = (*head).wrapping_sub(*tail);
        if *dropped > 0 {
            // Report length including CRLF.
            used += "[log] dropped ".len()
                + 10 // up to ten decimal digits for the count
                + " lines".len()
                + 2;
        }
        used
    }
}

/// Copy pending log bytes into `buf`; returns the number of bytes written.
///
/// A pending `[log] dropped N lines` report is emitted first so loss is
/// always visible to the host. Raw bytes are streamed as-is: a consumer that
/// drains in chunks may split a line across reads (the byte stream stays
/// correct); line atomicity is guaranteed for *writes*, not for chunked
/// reads.
pub fn log_take(buf: &mut [u8]) -> usize {
    let _lock = LogLock::acquire();
    unsafe {
        let mut written = 0usize;
        let dropped = core::ptr::addr_of_mut!(LOG_DROPPED);
        if *dropped > 0 && !buf.is_empty() {
            let mut report = LogLine::new();
            write!(report, "[log] dropped {} lines", *dropped).ok();
            if report.len + 2 <= buf.len() {
                buf[..report.len].copy_from_slice(&report.buf[..report.len]);
                buf[report.len] = b'\r';
                buf[report.len + 1] = b'\n';
                written = report.len + 2;
                *dropped = 0;
            }
            // If even the report does not fit, leave it for the next drain.
        }
        let head = core::ptr::addr_of!(LOG_HEAD);
        let tail = core::ptr::addr_of_mut!(LOG_TAIL);
        let buf_mem = core::ptr::addr_of!(LOG_BUF);
        let used = (*head).wrapping_sub(*tail);
        let n = used.min(buf.len() - written);
        for i in 0..n {
            buf[written + i] = (*buf_mem)[(*tail + i) & LOG_MASK];
        }
        *tail = (*tail).wrapping_add(n);
        written + n
    }
}

/// One wire transfer: `[SWD] req=<request> ack=<ack> data=<word>` (the data
/// word is only present for reads; a failed read reports zero).
pub(crate) fn log_swd_transfer(request: u8, ack: u8, data: u32, is_read: bool) {
    let mut line = LogLine::new();
    write!(line, "[SWD] req={:02x} ack={:02x}", request, ack).ok();
    if is_read {
        write!(line, " data={:08x}", data).ok();
    }
    line.emit();
}

/// Caller-supplied status line, e.g. `[PWR] target 3.3V sense: HIGH`.
/// Flows through the same atomic ring as [DAP]/[SWD] so it is never torn by
/// concurrent endpoint writes.
pub fn log_status(text: &str) {
    let mut line = LogLine::new();
    write!(line, "{text}").ok();
    line.emit();
}

/// One executed CMSIS-DAP command: `[DAP] c=<cmd> n=<request bytes consumed>
/// g=<response bytes generated> d=<first response bytes, hex>`.
pub(crate) fn log_dap_command(
    command: u8,
    request_processed: usize,
    response_generated: usize,
    response: &[u8],
) {
    let mut line = LogLine::new();
    write!(
        line,
        "[DAP] c={:02x} n={} g={} d=",
        command, request_processed, response_generated
    )
    .ok();
    for &b in response.iter().take(3) {
        write!(line, "{:02x}", b).ok();
    }
    line.emit();
}

/// DAP_Connect result with the effective SWD timing.
pub(crate) fn log_dap_connect(port: u8, wait: u32, turn: u32, idle: u32) {
    let mut line = LogLine::new();
    write!(
        line,
        "[DAP] connect port={:02x} wait={:08x} turn={:02x} idle={:02x}",
        port, wait, turn, idle
    )
    .ok();
    line.emit();
}

/// DAP_SWJ_Clock request and the resulting wait-cycle setting.
pub(crate) fn log_dap_swj_clock(request_hz: u32, wait: u32, turn: u32, idle: u32) {
    let mut line = LogLine::new();
    write!(
        line,
        "[DAP] swj_clock req={:08x} -> wait={:08x} turn={:02x} idle={:02x}",
        request_hz, wait, turn, idle
    )
    .ok();
    line.emit();
}

/// DAP_SWJ_Sequence bit count.
pub(crate) fn log_dap_swj_sequence(bits: usize) {
    let mut line = LogLine::new();
    write!(line, "[DAP] swj_seq bits={:04x}", bits).ok();
    line.emit();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Serializes the tests below: they share the global ring, and a
    /// draining test overlapping a filling test could otherwise livelock
    /// (one keeps producing while the other waits for an empty ring).
    static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    fn test_guard() -> std::sync::MutexGuard<'static, ()> {
        TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner())
    }

    #[test]
    fn take_reports_dropped_lines() {
        let _guard = test_guard();
        // Overflow the ring with lines, then verify the loss is reported.
        for _ in 0..2000 {
            push_line(b"[SWD] req=02 ack=01 data=2ba01477");
        }
        let mut buf = [0u8; 256];
        let mut acc: Vec<u8> = Vec::new();
        // Drain until empty (bounded as insurance against future edits);
        // the accumulated text must carry the report.
        for _ in 0..4096 {
            let n = log_take(&mut buf);
            if n == 0 {
                break;
            }
            acc.extend_from_slice(&buf[..n]);
        }
        let text = std::str::from_utf8(&acc).unwrap();
        assert!(
            text.contains("[log] dropped "),
            "drop report must be emitted on drain, got: {:?}",
            &text[..text.len().min(80)]
        );
    }

    #[test]
    fn pushes_are_line_atomic() {
        let _guard = test_guard();
        // Fill until a further 3-byte push would exceed the reserve; the
        // next (longer) line must then be dropped whole, not partially.
        while log_pending() + 3 + LOG_RESERVE <= LOG_BUF_SIZE {
            push_line(b"A");
        }
        log_swd_transfer(0x02, 0x01, 0x2ba0_1477, true);
        let mut buf = [0u8; 512];
        let mut acc: Vec<u8> = Vec::new();
        loop {
            let n = log_take(&mut buf);
            if n == 0 {
                break;
            }
            acc.extend_from_slice(&buf[..n]);
        }
        let text = std::str::from_utf8(&acc).unwrap();
        assert!(
            !text.contains("[SWD]"),
            "the oversized push must be dropped whole, not partially written"
        );
        assert!(text.contains("A\r\n"));
    }
}
