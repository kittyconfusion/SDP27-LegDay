#![no_std]
#![no_main]

//! Standalone display demo. D8 and D13 each close to 3V3 through 1 kΩ.
//! Real FAT files, synthetic frames. No IMU or pressure hardware is sampled.
#[path = "epaper/inspection.rs"]
mod inspection;
#[path = "epaper/navigation.rs"]
mod navigation;
#[path = "epaper/oled.rs"]
mod oled;
#[path = "epaper/panel.rs"]
mod panel;
#[path = "epaper/sd.rs"]
mod sd;
#[path = "epaper/storage.rs"]
mod storage;
use esp_hal::{
    i2c::master::{Config, I2c, SoftwareTimeout},
    time::{Duration, Rate},
};
use legday_core::leg_file::RecordingBlock;
use navigation::{Menu, NEXT, Navigation, PREV, Page};
use storage::{Catalog, Storage};
static CATALOG: ConstStaticCell<Catalog> = ConstStaticCell::new(Catalog::new());
static BLOCK: ConstStaticCell<RecordingBlock> = ConstStaticCell::new(RecordingBlock::new());

use esp_backtrace as _;
use esp_hal::{
    delay::Delay,
    gpio::{Input, InputConfig, Pull},
    time::Instant,
};
use esp_println::println;
use panel::Panel;
use static_cell::ConstStaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

const WIDTH: usize = 296;
const HEIGHT: usize = 128;
const STRIDE: usize = HEIGHT / 8;
struct Frame([u8; WIDTH * STRIDE]);
static IMAGE: ConstStaticCell<Frame> = ConstStaticCell::new(Frame([0xff; WIDTH * STRIDE]));

// Five columns per glyph, with the top pixel at bit zero.
fn glyph(ch: u8) -> [u8; 5] {
    match ch {
        b'0' => [62, 81, 73, 69, 62],
        b'1' => [0, 66, 127, 64, 0],
        b'2' => [98, 81, 73, 73, 70],
        b'3' => [34, 65, 73, 73, 54],
        b'4' => [24, 20, 18, 127, 16],
        b'5' => [39, 69, 69, 69, 57],
        b'6' => [62, 73, 73, 73, 50],
        b'7' => [1, 113, 9, 5, 3],
        b'8' => [54, 73, 73, 73, 54],
        b'9' => [38, 73, 73, 73, 62],
        b'>' => [0, 65, 34, 20, 8],
        b':' => [0, 54, 54, 0, 0],
        b'-' => [8, 8, 8, 8, 8],
        b'B' => [127, 73, 73, 73, 54],
        b'C' => [62, 65, 65, 65, 34],
        b'H' => [127, 8, 8, 8, 127],
        b'V' => [31, 32, 64, 32, 31],
        b'X' => [99, 20, 8, 20, 99],
        b'.' => [0, 96, 96, 0, 0],
        b'A' => [126, 9, 9, 9, 126],
        b'D' => [127, 65, 65, 34, 28],
        b'E' => [127, 73, 73, 73, 65],
        b'F' => [127, 9, 9, 9, 1],
        b'G' => [62, 65, 73, 73, 122],
        b'I' => [0, 65, 127, 65, 0],
        b'J' => [32, 64, 65, 63, 1],
        b'K' => [127, 8, 20, 34, 65],
        b'L' => [127, 64, 64, 64, 64],
        b'M' => [127, 2, 12, 2, 127],
        b'N' => [127, 4, 8, 16, 127],
        b'O' => [62, 65, 65, 65, 62],
        b'P' => [127, 9, 9, 9, 6],
        b'R' => [127, 9, 25, 41, 70],
        b'S' => [38, 73, 73, 73, 50],
        b'T' => [1, 1, 127, 1, 1],
        b'U' => [63, 64, 64, 64, 63],
        b'W' => [63, 64, 56, 64, 63],
        b'Y' => [7, 8, 112, 8, 7],
        b'Q' => [62, 65, 81, 33, 94],
        b'Z' => [97, 81, 73, 69, 67],
        b'_' => [64; 5],
        b'~' => [8, 4, 8, 16, 8],
        b' ' => [0; 5],
        _ => [2, 1, 89, 9, 6],
    }
}

impl Frame {
    fn dot(&mut self, x: usize, y: usize) {
        // Landscape: each vertical column on screen is one 16-byte controller row.
        let rotated_y = HEIGHT - 1 - y;
        self.0[x * STRIDE + rotated_y / 8] &= !(0x80 >> (rotated_y % 8));
    }

    fn text(&mut self, x: usize, y: usize, text: &str) {
        for (i, ch) in text.bytes().enumerate() {
            for (column, bits) in glyph(ch).into_iter().enumerate() {
                for row in 0..7 {
                    if bits & (1 << row) != 0 {
                        for dx in 0..2 {
                            for dy in 0..2 {
                                self.dot(x + 12 * i + 2 * column + dx, y + 2 * row + dy);
                            }
                        }
                    }
                }
            }
        }
    }

    fn number(&mut self, y: usize, label: &str, n: u32) {
        self.text(26, y, label);
        self.text(26 + 12 * label.len(), y, itoa::Buffer::new().format(n));
    }

    fn menu(&mut self, menu: &Menu) {
        self.0.fill(0xff);
        self.text(8, 7, menu.title());
        let suffix = match menu.page {
            Page::Info => " INFO",
            Page::Readback => " FIRST",
            _ => "",
        };
        self.text(8 + 12 * menu.title().len(), 7, suffix);
        for x in 6..290 {
            self.dot(x, 26);
            self.dot(x, 27);
        }
        let first = menu.first_visible();
        for i in (first..menu.len()).take(4) {
            let line = menu.line(i);
            let item = line.text();
            let y = 32 + (i - first) * 24;
            self.text(26, y + 5, item);
            if i == menu.row {
                for dx in 0..9 {
                    for dy in dx..17 - dx {
                        self.dot(7 + dx, y + 3 + dy);
                    }
                }
                if menu.invert || matches!(menu.page, Page::Files | Page::Trash) {
                    let first_byte = (HEIGHT - y - 24) / 8;
                    let end = 26 + 12 * item.len();
                    for x in 22..end {
                        let start = x * STRIDE + first_byte;
                        for byte in &mut self.0[start..start + 3] {
                            *byte = !*byte;
                        }
                    }
                }
            }
        }
        // Four rows fit. The thumb shows where the cursor is in a longer list.
        if menu.len() > 4 {
            let top = 33 + (menu.row * 80) / (menu.len() - 1);
            for y in 33..127 {
                self.dot(242, y);
                if (top..top + 14).contains(&y) {
                    for x in 240..244 {
                        self.dot(x, y);
                    }
                }
            }
        }
        match menu.page {
            Page::Settings => {
                self.text(130, 37, if menu.invert { "INVERT" } else { "ARROW" });
                self.text(130, 61, if menu.short_sleep { "2 MIN" } else { "10 MIN" });
            }
            Page::Diagnostics => {
                self.text(
                    26,
                    61,
                    match menu.oled {
                        Some(0x3c) => "I2C ACK 0X3C",
                        Some(0x3d) => "I2C ACK 0X3D",
                        _ => "OLED OFFLINE",
                    },
                );
                self.text(26, 85, "IMUS OFFLINE");
                if menu.online {
                    self.number(109, "SD FILES ", menu.count as u32)
                } else {
                    self.text(26, 109, "SD OFFLINE")
                }
            }
            Page::Files | Page::Trash if menu.len() == 1 => self.text(26, 85, "NO FILES"),
            Page::Confirm => {
                self.text(26, 85, menu.selected.text());
                self.text(26, 109, "RECOVERABLE");
            }
            Page::Replace => {
                self.text(26, 85, menu.selected.text());
                self.text(26, 109, "OLD TO TRASH");
            }
            Page::New | Page::Recording => {
                self.text(26, 85, menu.output.text());
                self.text(26, 109, "SYNTHETIC 225 HZ");
            }
            Page::Stopped => {
                self.text(26, 61, menu.output.text());
                self.number(85, "SECONDS ", menu.elapsed_seconds as u32);
                self.number(109, "FRAMES ", menu.frames);
            }
            Page::Error => {
                self.text(26, 61, menu.error);
                self.text(26, 85, "CHECK SD CARD");
            }
            _ => {}
        }
    }
}

fn base(
    panel: &mut Panel,
    frame: &mut Frame,
    menu: &Menu,
    mut poll: impl FnMut(),
) -> Result<(), &'static str> {
    panel.initialize()?;
    frame.menu(menu);
    let start = Instant::now();
    panel.command(0x24, &frame.0)?;
    let black_us = start.elapsed().as_micros();
    poll();
    frame.0.fill(0xff);
    frame.text(246, 7, "DEMO");
    for byte in &mut frame.0 {
        *byte = !*byte;
    }
    let start = Instant::now();
    panel.command(0x26, &frame.0)?;
    let transfer_us = black_us + start.elapsed().as_micros();
    let ms = panel.refresh(0xf4, &mut poll)?;
    println!(
        "Base: 9472 pixel bytes, SPI {} us, refresh {} ms",
        transfer_us, ms
    );
    // V4 differential updates use both planes as the previous image.
    frame.menu(menu);
    frame.text(246, 7, "DEMO");
    panel.command(0x24, &frame.0)?;
    poll();
    panel.command(0x26, &frame.0)?;
    Ok(())
}

// Everything that changes fits to the left of the red DEMO badge.
const MENU_WIDTH: usize = 244;

fn update(
    panel: &mut Panel,
    frame: &mut Frame,
    requested: &Menu,
    mut poll: impl FnMut(),
) -> Result<(), &'static str> {
    frame.menu(requested);
    // A cursor-only write assumes the rest of the controller RAM still holds
    // this page. Send the entire menu even on a single tap, so an older page
    // can't reappear behind the cursor. Keep the fast partial waveform.
    let pixels = &frame.0[..MENU_WIDTH * STRIDE];
    let start = Instant::now();
    panel.command(0x44, &[0, (STRIDE - 1) as u8])?;
    panel.command(0x45, &[0, 0, (MENU_WIDTH - 1) as u8, 0])?;
    panel.command(0x4e, &[0])?;
    panel.command(0x4f, &[0, 0])?;
    panel.command(0x24, &[])?;
    // At 1 MHz each chunk takes about 4 ms. Keep sampling the keys between chunks.
    for chunk in pixels.chunks(32 * STRIDE) {
        panel.send(esp_hal::gpio::Level::High, chunk)?;
        poll();
    }
    let transfer_us = start.elapsed().as_micros();
    let ms = panel.refresh(0x1c, poll)?;
    println!(
        "Partial {}x{}: {} pixel bytes, SPI {} us, refresh {} ms",
        MENU_WIDTH,
        HEIGHT,
        pixels.len(),
        transfer_us,
        ms
    );
    Ok(())
}

const BUILD: &str = "LEGDAY HOME v8 / ROT180";

#[derive(Debug, PartialEq, Eq)]
enum DisplayState {
    Awake,
    Asleep,
    RetryOnPress,
}

fn run(
    panel: &mut Panel,
    prev: Input<'static>,
    next: Input<'static>,
    mut screen: Option<oled::Oled>,
    mut sd: Storage<'_, sd::Card>,
) -> ! {
    let frame = IMAGE.take();
    let delay = Delay::new();
    let boot = Instant::now();
    let mut nav = Navigation::default();
    nav.target.oled = screen.as_ref().map(|o| o.address);
    match sd.scan() {
        Ok(()) => {
            println!(
                "SD mounted: {} files, {} in trash",
                sd.catalog.count, sd.catalog.trashed
            );
            for name in sd.catalog.list(false).iter().take(4) {
                println!(
                    "SD {} {:?}",
                    name.text(),
                    sd.info(*name)
                        .map(|info| (info.bytes, info.header, info.first_summary()))
                );
            }
        }
        Err(e) => println!("SD scan: {}", e),
    }
    nav.target.sync_list(&sd);
    let mut shown = nav.target;
    let keys = || (u8::from(prev.is_high()) * PREV) | (u8::from(next.is_high()) * NEXT);
    let sample = |nav: &mut Navigation| {
        let action = nav.sample(boot.elapsed().as_millis(), keys());
        if let Some(key) = action {
            println!("Released D13={} D8={}", key & PREV != 0, key & NEXT != 0);
        }
        action
    };

    // Start on the first item. The first cursor movement is always the user's.
    let mut state = DisplayState::Asleep;
    let mut redraw = true;
    let mut last_use = Instant::now();
    let mut last_log = Instant::now();
    loop {
        if let Some(action) = sample(&mut nav) {
            last_use = Instant::now();
            if state == DisplayState::RetryOnPress {
                // A retry only restores the screen. Never re-run a menu action.
                redraw = true;
            } else {
                nav.apply(action, shown.page);
            }
        }
        let now = boot.elapsed().as_millis();
        let mut result = Ok(());
        if state != DisplayState::RetryOnPress && nav.settle(&shown) {
            result = nav.target.select(&mut sd, now);
            if result.is_ok() {
                match nav.target.page {
                    Page::Recording => {
                        nav.target.start_ms = boot.elapsed().as_millis();
                        println!("SD created {} synthetic", nav.target.output.text());
                    }
                    Page::Stopped => println!(
                        "SD closed and verified {} frames={} {:?}",
                        nav.target.output.text(),
                        nav.target.frames,
                        nav.target.info.first_summary()
                    ),
                    Page::File => {
                        println!(
                            "SD {} {:?}",
                            nav.target.selected.text(),
                            nav.target.info.first_summary()
                        )
                    }
                    _ => {}
                }
            }
        }
        if result.is_ok() && nav.target.page == Page::Recording {
            result = sd.tick(boot.elapsed().as_millis() - nav.target.start_ms);
        }
        if let Err(error) = result {
            println!("SD error: {}", error);
            sd.abort();
            nav.target.fail(error);
        }
        nav.target.sync_list(&sd);

        let requested = nav.target;
        let sleeping = state == DisplayState::Asleep && !redraw && requested == shown;
        oled::sync(
            &mut screen,
            &requested,
            boot.elapsed().as_millis(),
            sleeping,
        );
        if redraw || (state != DisplayState::RetryOnPress && requested != shown) {
            redraw = false;
            let mut write_error = None;
            let poll = || {
                if requested.page == Page::Recording && write_error.is_none() {
                    write_error = sd
                        .tick(boot.elapsed().as_millis() - requested.start_ms)
                        .err();
                }
                oled::sync(&mut screen, &requested, boot.elapsed().as_millis(), false);
                if let Some(action) = sample(&mut nav) {
                    nav.apply(action, shown.page);
                }
            };
            println!(
                "Drawing {:?} / {} from {:?}",
                requested.page,
                requested.line(requested.row).text(),
                state
            );
            let result = if state == DisplayState::Awake {
                update(panel, frame, &requested, poll)
            } else {
                base(panel, frame, &requested, poll)
            };
            if let Some(error) = write_error {
                sd.abort();
                nav.target.fail(error);
                println!("SD error during refresh: {}", error);
            }
            match result {
                Ok(()) => {
                    shown = requested;
                    state = DisplayState::Awake;
                    println!("Ready {:?} row {}", shown.page, shown.row + 1);
                }
                Err(error) => {
                    println!("Display error: {}. Press either button to redraw.", error);
                    state = DisplayState::RetryOnPress;
                    nav = Navigation::default();
                    nav.target = requested;
                    if requested.page == Page::Recording {
                        sd.abort();
                        nav.target.fail("DISPLAY ERROR");
                        oled::sync(&mut screen, &nav.target, boot.elapsed().as_millis(), false);
                    }
                }
            }
            last_use = Instant::now();
        } else if state == DisplayState::Awake
            && shown.page != Page::Recording
            && keys() == 0
            && last_use.elapsed().as_millis() >= if shown.short_sleep { 120_000 } else { 600_000 }
        {
            state = match panel.sleep() {
                Ok(()) => DisplayState::Asleep,
                Err(_) => DisplayState::RetryOnPress,
            };
            println!(
                "Panel {:?}. Next menu change triggers a base refresh.",
                state
            );
        }
        if last_log.elapsed().as_millis() >= 5000 {
            println!(
                "{} | {:?} row {} | {:?} | D13={} D8={} BUSY={} OLED={:x?}",
                BUILD,
                shown.page,
                shown.row + 1,
                state,
                prev.is_high(),
                next.is_high(),
                panel.is_busy(),
                screen.as_ref().map(|o| o.address)
            );
            last_log = Instant::now();
        }
        delay.delay_millis(5);
    }
}

#[esp_hal::main]
fn main() -> ! {
    let mut p = esp_hal::init(esp_hal::Config::default());
    println!("{} | boot", BUILD);
    let mut panel = Panel::new(
        p.SPI3, p.GPIO6, p.GPIO7, p.GPIO8, p.GPIO9, p.GPIO10, p.GPIO44,
    );
    // J10 buttons idle low. The Nano's buffered D13 LED follows Previous.
    let pull_down = InputConfig::default().with_pull(Pull::Down);
    let prev = Input::new(p.GPIO48, pull_down); // D13, J10 pin 4
    let next = Input::new(p.GPIO17, pull_down); // D8, J10 pin 2

    // Check for a stuck line before handing A4/A5 to the OLED driver.
    let idle = {
        let pull_up = InputConfig::default().with_pull(Pull::Up);
        let sda = Input::new(p.GPIO11.reborrow(), pull_up);
        let scl = Input::new(p.GPIO12.reborrow(), pull_up);
        Delay::new().delay_millis(10);
        println!(
            "{} | A4 high={} A5 high={}",
            BUILD,
            sda.is_high(),
            scl.is_high()
        );
        sda.is_high() && scl.is_high()
    };
    let oled = if idle {
        let config = Config::default()
            .with_frequency(Rate::from_khz(100))
            .with_software_timeout(SoftwareTimeout::Transaction(Duration::from_millis(25)));
        let bus = I2c::new(p.I2C0, config)
            .unwrap()
            .with_sda(p.GPIO11)
            .with_scl(p.GPIO12);
        oled::Oled::probe(bus)
    } else {
        println!("OLED probe skipped: I2C line held low");
        None
    };
    println!(
        "LegDay SD demo. A4/A5 OLED: {:x?}",
        oled.as_ref().map(|o| o.address)
    );
    let manager = sd::init(p.SPI2, p.GPIO47, p.GPIO21, p.GPIO18, p.GPIO38);
    let volume = manager.as_ref().and_then(|m| {
        m.open_volume(embedded_sdmmc::VolumeIdx(0))
            .map_err(|e| println!("SD mount: {:?}", e))
            .ok()
    });
    let root = volume.as_ref().and_then(|v| {
        v.open_root_dir()
            .map_err(|e| println!("SD root: {:?}", e))
            .ok()
    });
    let storage = Storage::new(root, CATALOG.take(), BLOCK.take());
    run(&mut panel, prev, next, oled, storage)
}
