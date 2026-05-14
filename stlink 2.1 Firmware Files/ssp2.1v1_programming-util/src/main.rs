use crossterm::{
    cursor,
    event::{self, Event, KeyCode, KeyEvent},
    execute, queue,
    style::{Color, Print, ResetColor, SetForegroundColor},
    terminal::{self, ClearType},
};
use std::{
    env, fs,
    io::{self, Write},
    path::PathBuf,
    process::{Command, Stdio},
    time::Duration,
};

#[cfg(target_os = "windows")]
mod windows_console {
    use std::os::windows::ffi::OsStrExt;
    use std::ffi::OsStr;

    extern "system" {
        fn AttachConsole(pid: u32) -> i32;
        fn GetStdHandle(std_handle: u32) -> *mut std::ffi::c_void;
        fn SetStdHandle(std_handle: u32, handle: *mut std::ffi::c_void) -> i32;
    }

    const STD_OUTPUT_HANDLE: u32 = 0xFFFFFFF5u32;
    const STD_ERROR_HANDLE: u32 = 0xFFFFFFF4u32;
    const STD_INPUT_HANDLE: u32 = 0xFFFFFFF6u32;
    const ATTACH_PARENT_PROCESS: u32 = u32::MAX;

    pub fn attach_to_parent_console() {
        unsafe {
            AttachConsole(ATTACH_PARENT_PROCESS);
        }
    }
}

#[cfg(target_os = "windows")]
use windows_console::attach_to_parent_console;

// ─── Embedded firmware ────────────────────────────────────────────────────────

const BOOT_DFU_BYTES: &[u8] = include_bytes!("../boot_dfu.bin");
const BOOT_JUMP_BYTES: &[u8] = include_bytes!("../boot_jump.bin");
const DFU_ADDR: &str = "0x801c000";
const JUMP_ADDR: &str = "0x8000000";

// ─── Log ─────────────────────────────────────────────────────────────────────

#[derive(Clone)]
enum LogLevel {
    Info,
    Ok,
    Warn,
    Error,
    Raw,
}

#[derive(Clone)]
struct LogEntry {
    level: LogLevel,
    text: String,
}

struct Log {
    entries: Vec<LogEntry>,
    scroll: usize,
    height: usize,
}

impl Log {
    fn new() -> Self {
        Log {
            entries: Vec::new(),
            scroll: 0,
            height: 10,
        }
    }

    fn push(&mut self, level: LogLevel, text: &str) {
        for line in text.lines() {
            self.entries.push(LogEntry {
                level: level.clone(),
                text: line.to_string(),
            });
        }
        // Auto-scroll to bottom
        let len = self.entries.len();
        self.scroll = if len > self.height {
            len - self.height
        } else {
            0
        };
    }

    fn info(&mut self, s: &str) {
        self.push(LogLevel::Info, s);
    }
    fn ok(&mut self, s: &str) {
        self.push(LogLevel::Ok, s);
    }
    fn warn(&mut self, s: &str) {
        self.push(LogLevel::Warn, s);
    }
    fn error(&mut self, s: &str) {
        self.push(LogLevel::Error, s);
    }
    fn raw(&mut self, s: &str) {
        self.push(LogLevel::Raw, s);
    }

    fn scroll_up(&mut self) {
        if self.scroll > 0 {
            self.scroll -= 1;
        }
    }
    fn scroll_down(&mut self) {
        let max = self.entries.len().saturating_sub(self.height);
        if self.scroll < max {
            self.scroll += 1;
        }
    }
}

// ─── Config ───────────────────────────────────────────────────────────────────

struct Config {
    st_flash: PathBuf,
    dfu_bin: PathBuf,
    jump_bin: PathBuf,
}

impl Config {
    fn load(log: &mut Log) -> Result<Self, String> {
        let exe_dir = env::current_exe()
            .ok()
            .and_then(|p| p.parent().map(|p| p.to_path_buf()))
            .unwrap_or_else(|| PathBuf::from("."));

        let cfg_path = exe_dir.join("config.toml");
        let raw = fs::read_to_string(&cfg_path).unwrap_or_default();

        if raw.is_empty() {
            log.warn("No config.toml found — assuming st-flash is on PATH");
        } else {
            log.info(&format!("Loaded config: {}", cfg_path.display()));
        }

        fn get(raw: &str, key: &str, default: &str) -> String {
            for line in raw.lines() {
                let line = line.trim();
                if line.starts_with(key) {
                    if let Some(v) = line.splitn(2, '=').nth(1) {
                        return v.trim().trim_matches('"').to_string();
                    }
                }
            }
            default.to_string()
        }

        let st_flash = PathBuf::from(get(&raw, "st_flash", "st-flash"));
        log.info(&format!("st-flash: {}", st_flash.display()));

        let tmp_dir = std::env::temp_dir().join("stlink-flasher");
        fs::create_dir_all(&tmp_dir).map_err(|e| format!("Cannot create temp dir: {}", e))?;

        let dfu_bin = tmp_dir.join("boot_dfu.bin");
        let jump_bin = tmp_dir.join("boot_jump.bin");

        fs::write(&dfu_bin, BOOT_DFU_BYTES)
            .map_err(|e| format!("Cannot write boot_dfu.bin: {}", e))?;
        fs::write(&jump_bin, BOOT_JUMP_BYTES)
            .map_err(|e| format!("Cannot write boot_jump.bin: {}", e))?;

        log.ok(&format!(
            "Firmware extracted: boot_dfu={} B  boot_jump={} B",
            BOOT_DFU_BYTES.len(),
            BOOT_JUMP_BYTES.len()
        ));

        Ok(Config {
            st_flash,
            dfu_bin,
            jump_bin,
        })
    }
}

// ─── Device detection ─────────────────────────────────────────────────────────

#[derive(Clone, Debug)]
struct StLinkDevice {
    serial: String,
    index: usize,
}

fn probe_devices(cfg: &Config, log: &mut Log) -> Vec<StLinkDevice> {
    log.info("Probing connected ST-Link devices (st-info --probe)...");

    // Try st-info --probe first, fall back to st-flash --probe
    let output = Command::new("st-info")
        .arg("--probe")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .output()
        .or_else(|_| {
            Command::new(&cfg.st_flash)
                .arg("--probe")
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .output()
        });

    let output = match output {
        Ok(o) => o,
        Err(e) => {
            log.warn(&format!(
                "Probe unavailable: {} — assuming no existing devices",
                e
            ));
            return vec![];
        }
    };

    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );

    // Log raw probe output at Raw level
    for line in text.lines() {
        if !line.trim().is_empty() {
            log.raw(&format!("  probe> {}", line));
        }
    }

    // Parse serials from lines like: "  serial: 066CFF..."
    let mut devices = Vec::new();
    let mut idx = 0usize;
    for line in text.lines() {
        let trimmed = line.trim().to_lowercase();
        if trimmed.starts_with("serial") || trimmed.contains("serial:") {
            let serial = line
                .split(':')
                .nth(1)
                .unwrap_or("unknown")
                .trim()
                .to_string();
            if !serial.is_empty() && serial != "unknown" {
                log.info(&format!("  Found device [{}] serial: {}", idx, serial));
                devices.push(StLinkDevice { serial, index: idx });
                idx += 1;
            }
        }
    }

    if devices.is_empty() {
        log.warn("No existing ST-Link devices found — board is blank or not connected yet");
    } else {
        log.ok(&format!(
            "{} existing ST-Link device(s) detected",
            devices.len()
        ));
    }

    devices
}

// ─── Layout ───────────────────────────────────────────────────────────────────

struct Layout {
    cols: u16,
    rows: u16,
    log_top: u16,
    log_rows: u16,
}

impl Layout {
    fn measure() -> Self {
        let (cols, rows) = terminal::size().unwrap_or((80, 24));
        let status_rows = 10u16;
        let log_top = 5 + 1 + status_rows + 1;
        let log_rows = rows.saturating_sub(log_top + 1).max(4);
        Layout {
            cols,
            rows,
            log_top,
            log_rows,
        }
    }
}

// ─── Status pane ─────────────────────────────────────────────────────────────

#[derive(Clone, PartialEq)]
enum StatusKind {
    Pending,
    Running,
    Ok,
    Fail,
    Info,
}

#[derive(Clone)]
struct StatusLine {
    kind: StatusKind,
    text: String,
}

impl StatusLine {
    fn pending(t: &str) -> Self {
        StatusLine {
            kind: StatusKind::Pending,
            text: t.into(),
        }
    }
    fn info(t: &str) -> Self {
        StatusLine {
            kind: StatusKind::Info,
            text: t.into(),
        }
    }
}

// ─── Render ───────────────────────────────────────────────────────────────────

fn render(
    out: &mut impl Write,
    layout: &Layout,
    log: &mut Log,
    status_lines: &[StatusLine],
    footer: &str,
) -> io::Result<()> {
    queue!(out, terminal::Clear(ClearType::All), cursor::MoveTo(0, 0))?;

    let w = layout.cols as usize;

    // ── Header ──────────────────────────────────────────────────────────────
    let title = "ST-Link V2.1 Clone Board Flasher";
    let sub = "Jolt Connect DFU Bootloader";
    let tpad = w.saturating_sub(title.len() + 2) / 2;
    let spad = w.saturating_sub(sub.len() + 2) / 2;

    queue!(
        out,
        SetForegroundColor(Color::Cyan),
        Print(format!("╔{}╗\n", "═".repeat(w - 2))),
        Print(format!(
            "║{}{title}{:rpad$}║\n",
            " ".repeat(tpad),
            "",
            rpad = w - 2 - tpad - title.len()
        )),
        Print(format!(
            "║{}{sub}{:rpad$}║\n",
            " ".repeat(spad),
            "",
            rpad = w - 2 - spad - sub.len()
        )),
        Print(format!("╚{}╝\n", "═".repeat(w - 2))),
        ResetColor,
    )?;

    // ── Status section ───────────────────────────────────────────────────────
    queue!(
        out,
        SetForegroundColor(Color::DarkGrey),
        Print(format!("─── Status {}\n", "─".repeat(w.saturating_sub(11)))),
        ResetColor,
    )?;

    for sl in status_lines.iter().take(layout.log_top as usize - 6) {
        let (color, icon) = match sl.kind {
            StatusKind::Pending => (Color::DarkGrey, "○"),
            StatusKind::Running => (Color::Yellow, "▶"),
            StatusKind::Ok => (Color::Green, "✔"),
            StatusKind::Fail => (Color::Red, "✘"),
            StatusKind::Info => (Color::White, "·"),
        };
        let max = w.saturating_sub(4);
        let text = if sl.text.len() > max {
            &sl.text[..max]
        } else {
            &sl.text
        };
        queue!(
            out,
            SetForegroundColor(color),
            Print(format!("  {} {}\n", icon, text)),
            ResetColor,
        )?;
    }

    // Pad to log divider row
    let used_status = status_lines.len().min((layout.log_top - 6) as usize);
    for _ in used_status..(layout.log_top as usize - 6) {
        queue!(out, Print("\n"))?;
    }

    // ── Log section ──────────────────────────────────────────────────────────
    log.height = layout.log_rows as usize;
    let total_entries = log.entries.len();
    let scroll_hint = format!(" ↑↓ scroll ({}/{})", log.scroll + 1, total_entries.max(1));
    let divider_fill = w.saturating_sub(9 + scroll_hint.len());

    queue!(
        out,
        SetForegroundColor(Color::DarkGrey),
        Print(format!(
            "─── Log {}{}\n",
            "─".repeat(divider_fill),
            scroll_hint
        )),
        ResetColor,
    )?;

    let visible: Vec<&LogEntry> = log
        .entries
        .iter()
        .skip(log.scroll)
        .take(layout.log_rows as usize)
        .collect();

    for entry in &visible {
        let (color, prefix) = match entry.level {
            LogLevel::Info => (Color::White, "   "),
            LogLevel::Ok => (Color::Green, " ✔ "),
            LogLevel::Warn => (Color::Yellow, " ! "),
            LogLevel::Error => (Color::Red, " ✘ "),
            LogLevel::Raw => (Color::DarkGrey, "   "),
        };
        let max_text = w.saturating_sub(4);
        let text = if entry.text.len() > max_text {
            &entry.text[..max_text]
        } else {
            &entry.text
        };
        queue!(
            out,
            SetForegroundColor(color),
            Print(format!("{}{}\n", prefix, text)),
            ResetColor,
        )?;
    }
    for _ in visible.len()..layout.log_rows as usize {
        queue!(out, Print("\n"))?;
    }

    // ── Footer ───────────────────────────────────────────────────────────────
    let fill = w.saturating_sub(5 + footer.len());
    queue!(
        out,
        SetForegroundColor(Color::DarkGrey),
        Print(format!("─── {} {}\n", footer, "─".repeat(fill))),
        ResetColor,
    )?;

    out.flush()
}

// ─── st-flash runner ─────────────────────────────────────────────────────────

fn run_st_flash(cfg: &Config, args: &[&str], log: &mut Log) -> bool {
    log.info(&format!("$ st-flash {}", args.join(" ")));

    match Command::new(&cfg.st_flash)
        .args(args)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .output()
    {
        Ok(out) => {
            let stdout = String::from_utf8_lossy(&out.stdout);
            let stderr = String::from_utf8_lossy(&out.stderr);
            if !stdout.trim().is_empty() {
                log.raw(&stdout);
            }
            if !stderr.trim().is_empty() {
                log.raw(&stderr);
            }
            if out.status.success() {
                log.ok("Command succeeded");
                true
            } else {
                log.error(&format!(
                    "Command failed (exit code {:?})",
                    out.status.code()
                ));
                false
            }
        }
        Err(e) => {
            log.error(&format!("Failed to launch st-flash: {}", e));
            false
        }
    }
}

// ─── Flash sequence ───────────────────────────────────────────────────────────

fn flash_board(
    cfg: &Config,
    out: &mut impl Write,
    layout: &Layout,
    log: &mut Log,
    board_num: usize,
    total: usize,
    serial_override: Option<&str>,
) -> bool {
    let note = serial_override
        .map(|s| format!(" [override serial: {}]", s))
        .unwrap_or_default();

    // Build optional --serial flags
    let serial_flags: Vec<String> = if let Some(s) = serial_override {
        vec!["--serial".to_string(), s.to_string()]
    } else {
        vec![]
    };
    let sf: Vec<&str> = serial_flags.iter().map(|s| s.as_str()).collect();

    macro_rules! redraw {
        ($status:expr, $footer:expr) => {
            let _ = render(out, layout, log, $status, $footer);
        };
    }

    let mut status = vec![
        StatusLine::info(&format!("Board {}/{}{}", board_num, total, note)),
        StatusLine::info(""),
        StatusLine::pending("1. Erase flash"),
        StatusLine::pending("2. Write DFU bootloader  → 0x801c000"),
        StatusLine::pending("3. Write jump stub        → 0x8000000"),
    ];
    redraw!(&status, "flashing… ↑↓ scroll log");

    // ── Step 1: Erase ────────────────────────────────────────────────────────
    status[2].kind = StatusKind::Running;
    status[2].text = "1. Erase flash  [running…]".into();
    redraw!(&status, "flashing…");
    log.info("── Step 1: Erase ──────────────────────────────────");

    let mut args: Vec<&str> = sf.clone();
    args.push("erase");
    let ok = run_st_flash(cfg, &args, log);

    status[2].kind = if ok { StatusKind::Ok } else { StatusKind::Fail };
    status[2].text = format!("1. Erase flash  [{}]", if ok { "OK" } else { "FAILED" });
    redraw!(&status, "flashing…");

    if !ok {
        log.error("Erase failed — aborting. Check SWD wiring and power.");
        return false;
    }

    // ── Step 2: Write DFU bootloader ─────────────────────────────────────────
    status[3].kind = StatusKind::Running;
    status[3].text = "2. Write DFU bootloader  [running…]".into();
    redraw!(&status, "flashing…");
    log.info("── Step 2: Write DFU bootloader ───────────────────");

    let dfu_str = cfg.dfu_bin.to_str().unwrap_or("boot_dfu.bin");
    let mut args: Vec<&str> = sf.clone();
    args.extend(["write", dfu_str, DFU_ADDR]);
    let ok = run_st_flash(cfg, &args, log);

    status[3].kind = if ok { StatusKind::Ok } else { StatusKind::Fail };
    status[3].text = format!(
        "2. Write DFU bootloader  → {}  [{}]",
        DFU_ADDR,
        if ok { "OK" } else { "FAILED" }
    );
    redraw!(&status, "flashing…");

    if !ok {
        log.error("DFU write failed. Is the chip erased? Is flash address correct?");
        return false;
    }

    // ── Step 3: Write jump stub ───────────────────────────────────────────────
    status[4].kind = StatusKind::Running;
    status[4].text = "3. Write jump stub  [running…]".into();
    redraw!(&status, "flashing…");
    log.info("── Step 3: Write jump stub ────────────────────────");

    let jump_str = cfg.jump_bin.to_str().unwrap_or("boot_jump.bin");
    let mut args: Vec<&str> = sf.clone();
    args.extend(["write", jump_str, JUMP_ADDR]);
    let ok = run_st_flash(cfg, &args, log);

    status[4].kind = if ok { StatusKind::Ok } else { StatusKind::Fail };
    status[4].text = format!(
        "3. Write jump stub  → {}  [{}]",
        JUMP_ADDR,
        if ok { "OK" } else { "FAILED" }
    );
    redraw!(&status, "flashing…");

    if ok {
        log.ok("Board flashed! Bootloader is ready.");
        log.info("Next: STLinkUpgrade.exe → Open in update mode → STM32 only → Upgrade");
    } else {
        log.error("Jump stub write failed. Scroll log ↑ for details.");
    }

    ok
}

// ─── Device select screen ────────────────────────────────────────────────────

/// Returns None = quit, Some(None) = new blank board, Some(Some(serial)) = override
fn device_select_screen(
    out: &mut impl Write,
    layout: &Layout,
    log: &mut Log,
    devices: &[StLinkDevice],
    board_num: usize,
    total: usize,
) -> Option<Option<String>> {
    if devices.is_empty() {
        let status = vec![
            StatusLine::info(&format!("Board {}/{}", board_num, total)),
            StatusLine::info(""),
            StatusLine::info("No existing ST-Link devices detected."),
            StatusLine::info("Connect the blank board via SWD then press ENTER."),
            StatusLine::info(""),
            StatusLine::info("  SWDIO  → SWDIO"),
            StatusLine::info("  SWDCLK → SWDCLK"),
            StatusLine::info("  GND    → GND"),
            StatusLine::info("  3.3V   → 3.3V"),
        ];
        let _ = render(out, layout, log, &status, "ENTER flash  Q quit");
        loop {
            match wait_key().unwrap_or(KeyCode::Null) {
                KeyCode::Enter => return Some(None),
                KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => return None,
                KeyCode::Up => {
                    log.scroll_up();
                    let _ = render(out, layout, log, &status, "ENTER flash  Q quit");
                }
                KeyCode::Down => {
                    log.scroll_down();
                    let _ = render(out, layout, log, &status, "ENTER flash  Q quit");
                }
                _ => {}
            }
        }
    }

    // Existing devices — offer selection
    let total_opts = devices.len() + 1; // last = new blank board
    let mut sel = devices.len(); // default = new blank board

    loop {
        let mut status = vec![
            StatusLine::info(&format!("Board {}/{}", board_num, total)),
            StatusLine::info(""),
            StatusLine::info("Existing ST-Link(s) detected. Select target:"),
            StatusLine::info(""),
        ];

        for (i, d) in devices.iter().enumerate() {
            let marker = if sel == i { "▶" } else { " " };
            status.push(StatusLine {
                kind: if sel == i {
                    StatusKind::Running
                } else {
                    StatusKind::Pending
                },
                text: format!(
                    "{} [{}] Override existing ST-Link  serial: {}",
                    marker, i, d.serial
                ),
            });
        }
        {
            let marker = if sel == devices.len() { "▶" } else { " " };
            status.push(StatusLine {
                kind: if sel == devices.len() {
                    StatusKind::Running
                } else {
                    StatusKind::Pending
                },
                text: format!(
                    "{} [{}] New blank board (auto-detect, no serial override)",
                    marker,
                    devices.len()
                ),
            });
        }

        let _ = render(
            out,
            layout,
            log,
            &status,
            "↑↓ / 0-9 select  ENTER confirm  Q quit",
        );

        match wait_key().unwrap_or(KeyCode::Null) {
            KeyCode::Up => {
                if sel > 0 {
                    sel -= 1;
                }
            }
            KeyCode::Down => {
                if sel < total_opts - 1 {
                    sel += 1;
                }
            }
            KeyCode::Char(c) if c.is_ascii_digit() => {
                let n = c.to_digit(10).unwrap() as usize;
                if n < total_opts {
                    sel = n;
                }
            }
            KeyCode::Enter => {
                if sel == devices.len() {
                    log.info("Target: new blank board");
                    return Some(None);
                } else {
                    let serial = devices[sel].serial.clone();
                    log.warn(&format!(
                        "Target: override existing device (serial {})",
                        serial
                    ));
                    log.warn(
                        "WARNING: this will overwrite existing ST-Link firmware on that device!",
                    );
                    return Some(Some(serial));
                }
            }
            KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => return None,
            KeyCode::PageUp => {
                log.scroll_up();
            }
            KeyCode::PageDown => {
                log.scroll_down();
            }
            _ => {}
        }
    }
}

// ─── Summary ─────────────────────────────────────────────────────────────────

fn show_summary(
    out: &mut impl Write,
    layout: &Layout,
    log: &mut Log,
    passed: usize,
    failed: usize,
    total: usize,
) -> io::Result<()> {
    log.info("─────────────────────────────────────────────────────");
    log.info(&format!(
        "Session complete — passed: {}/{}, failed: {}/{}",
        passed, total, failed, total
    ));

    let mut status = vec![
        StatusLine::info("── Session Complete ──────────────────────────────"),
        StatusLine::info(""),
        StatusLine {
            kind: StatusKind::Ok,
            text: format!("Passed : {}/{}", passed, total),
        },
    ];
    if failed > 0 {
        status.push(StatusLine {
            kind: StatusKind::Fail,
            text: format!("Failed : {}/{}", failed, total),
        });
    }
    status.push(StatusLine::info(""));
    status.push(StatusLine::info("For each flashed board:"));
    status.push(StatusLine::info(
        "  STLinkUpgrade.exe → Open in update mode → STM32 only → Upgrade",
    ));

    loop {
        let _ = render(out, layout, log, &status, "↑↓ scroll log  any key to exit");
        match wait_key()? {
            KeyCode::Up => {
                log.scroll_up();
            }
            KeyCode::Down => {
                log.scroll_down();
            }
            KeyCode::PageUp => {
                for _ in 0..5 {
                    log.scroll_up();
                }
            }
            KeyCode::PageDown => {
                for _ in 0..5 {
                    log.scroll_down();
                }
            }
            _ => break,
        }
    }
    Ok(())
}

// ─── Input ───────────────────────────────────────────────────────────────────

fn wait_key() -> io::Result<KeyCode> {
    loop {
        if event::poll(Duration::from_millis(100))? {
            if let Event::Key(KeyEvent { code, kind, .. }) = event::read()? {
                if kind == event::KeyEventKind::Press {
                    return Ok(code);
                }
            }
        }
    }
}

// ─── Main ────────────────────────────────────────────────────────────────────

fn main() -> io::Result<()> {
    #[cfg(target_os = "windows")]
    attach_to_parent_console();

    let mut stdout = io::stdout();
    terminal::enable_raw_mode()?;
    execute!(stdout, terminal::EnterAlternateScreen, cursor::Hide)?;

    let result = run_app(&mut stdout);

    execute!(stdout, terminal::LeaveAlternateScreen, cursor::Show)?;
    terminal::disable_raw_mode()?;
    result
}

fn run_app(out: &mut impl Write) -> io::Result<()> {
    let layout = Layout::measure();
    let mut log = Log::new();

    log.info("ST-Link Flasher starting");
    log.info(&format!(
        "Terminal: {}×{}, log rows: {}",
        layout.cols, layout.rows, layout.log_rows
    ));

    // ── Load config ───────────────────────────────────────────────────────────
    let cfg = match Config::load(&mut log) {
        Ok(c) => c,
        Err(e) => {
            log.error(&format!("Config error: {}", e));
            let status = vec![StatusLine {
                kind: StatusKind::Fail,
                text: format!("Config error: {}", e),
            }];
            let _ = render(out, &layout, &mut log, &status, "any key to exit");
            let _ = wait_key();
            return Ok(());
        }
    };

    // ── Verify st-flash ───────────────────────────────────────────────────────
    let st_flash_ok = cfg.st_flash.exists() || {
        Command::new(&cfg.st_flash)
            .arg("--version")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .is_ok()
    };

    if !st_flash_ok {
        log.error(&format!("st-flash not found: {}", cfg.st_flash.display()));
        log.error("Add to PATH or set st_flash in config.toml");
        let status = vec![
            StatusLine {
                kind: StatusKind::Fail,
                text: "st-flash not found".into(),
            },
            StatusLine::info(""),
            StatusLine::info("Create config.toml next to the exe:"),
            StatusLine::info("  st_flash = \"C:\\\\stlink\\\\bin\\\\st-flash.exe\""),
        ];
        let _ = render(out, &layout, &mut log, &status, "any key to exit");
        let _ = wait_key();
        return Ok(());
    }

    log.ok("st-flash: OK");

    // ── Board count ───────────────────────────────────────────────────────────
    let total: usize;
    {
        let status = vec![
            StatusLine::info("Ready."),
            StatusLine::info(""),
            StatusLine::info("How many boards do you want to flash?"),
            StatusLine::info("Press 1–9, or Q to quit."),
        ];
        let _ = render(out, &layout, &mut log, &status, "1-9 select  Q quit");

        total = loop {
            match wait_key()? {
                KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => return Ok(()),
                KeyCode::Char(c) if c.is_ascii_digit() && c != '0' => {
                    break c.to_digit(10).unwrap() as usize;
                }
                KeyCode::Up => {
                    log.scroll_up();
                    let _ = render(out, &layout, &mut log, &status, "1-9 select  Q quit");
                }
                KeyCode::Down => {
                    log.scroll_down();
                    let _ = render(out, &layout, &mut log, &status, "1-9 select  Q quit");
                }
                _ => {}
            }
        };
        log.info(&format!("Flashing {} board(s)", total));
    }

    let mut board = 1;
    let mut passed = 0;
    let mut failed = 0;

    while board <= total {
        // ── Probe ─────────────────────────────────────────────────────────────
        let devices = probe_devices(&cfg, &mut log);
        {
            // Redraw after probe so log is visible
            let status = vec![StatusLine::info(&format!(
                "Board {}/{} — probing done",
                board, total
            ))];
            let _ = render(out, &layout, &mut log, &status, "");
        }

        // ── Select target ────────────────────────────────────────────────────
        let selection = device_select_screen(out, &layout, &mut log, &devices, board, total);
        let serial_override: Option<String> = match selection {
            None => return show_summary(out, &layout, &mut log, passed, failed, board - 1),
            Some(s) => s,
        };

        // ── Flash ─────────────────────────────────────────────────────────────
        let ok = flash_board(
            &cfg,
            out,
            &layout,
            &mut log,
            board,
            total,
            serial_override.as_deref(),
        );

        if ok {
            passed += 1;
        } else {
            failed += 1;
        }

        // ── Post-flash pause (scrollable) ─────────────────────────────────────
        let post_status = vec![
            StatusLine {
                kind: if ok { StatusKind::Ok } else { StatusKind::Fail },
                text: format!(
                    "Board {}/{} — {}",
                    board,
                    total,
                    if ok {
                        "PASSED ✔"
                    } else {
                        "FAILED ✘ — scroll log ↑ for details"
                    }
                ),
            },
            StatusLine::info(""),
            if ok {
                StatusLine::info("Next: STLinkUpgrade.exe → Open in update mode → Upgrade")
            } else {
                StatusLine {
                    kind: StatusKind::Fail,
                    text: "Check the log for st-flash output and error details".into(),
                }
            },
        ];

        let footer = if board < total {
            "ENTER next board  ↑↓ scroll log  Q quit"
        } else {
            "ENTER finish      ↑↓ scroll log  Q quit"
        };

        loop {
            let _ = render(out, &layout, &mut log, &post_status, footer);
            match wait_key()? {
                KeyCode::Enter => break,
                KeyCode::Char('q') | KeyCode::Char('Q') | KeyCode::Esc => {
                    return show_summary(out, &layout, &mut log, passed, failed, total)
                }
                KeyCode::Up => {
                    log.scroll_up();
                }
                KeyCode::Down => {
                    log.scroll_down();
                }
                KeyCode::PageUp => {
                    for _ in 0..5 {
                        log.scroll_up();
                    }
                }
                KeyCode::PageDown => {
                    for _ in 0..5 {
                        log.scroll_down();
                    }
                }
                _ => {}
            }
        }

        board += 1;
    }

    show_summary(out, &layout, &mut log, passed, failed, total)
}
