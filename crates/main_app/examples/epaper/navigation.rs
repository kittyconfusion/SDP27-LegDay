//! Buttons are sampled while the display is busy. Only the latest
//! destination needs to be rendered once the current refresh finishes.

use super::inspection::{Field, IMUS};
use super::storage::{Info, Name, Result, Storage, Totals};
use embedded_sdmmc::BlockDevice;

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub enum Page {
    #[default]
    Home,
    Files,
    File,
    New,
    Replace,
    Recording,
    Stopped,
    Readback,
    Imu(usize),
    Pressure,
    Info,
    Diagnostics,
    Settings,
    Trash,
    Confirm,
    Error,
}

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct Menu {
    pub page: Page,
    pub row: usize,
    pub selected: Name,
    pub output: Name,
    pub saved_row: usize,
    pub info: Info,
    pub totals: Totals,
    frame_row: usize,
    pub retake: bool,
    pub in_trash: bool,
    pub count: usize,
    pub trashed: usize,
    pub online: bool,
    pub frames: u32,
    pub error: &'static str,
    window: [Name; 4],
    pub invert: bool,
    pub short_sleep: bool,
    pub oled: Option<u8>,
    pub start_ms: u64,
    pub elapsed_seconds: u64,
}

impl Menu {
    pub fn title(&self) -> &str {
        match self.page {
            Page::Home => "LEGDAY  HOME",
            Page::Files => "BROWSE RECORDINGS",
            Page::File | Page::Info | Page::Readback => self.selected.text(),
            Page::Imu(i) => IMUS[i],
            Page::Pressure => "PRESSURE ADC",
            Page::New => "NEW RECORDING",
            Page::Replace => "RE-RECORD",
            Page::Recording => "WRITING TO SD",
            Page::Stopped => "SAVED TO SD",
            Page::Diagnostics => "SENSOR DIAGNOSTICS",
            Page::Settings => "SETTINGS",
            Page::Trash => "TRASH",
            Page::Confirm if self.in_trash => "RESTORE FILE",
            Page::Confirm => "MOVE TO TRASH",
            Page::Error => "SD ERROR",
        }
    }

    fn items(&self) -> &'static [&'static str] {
        match self.page {
            Page::Home => &[
                "NEW RECORDING",
                "BROWSE RECORDINGS",
                "SENSOR DIAGNOSTICS",
                "SETTINGS",
                "TRASH",
            ],
            Page::File => &[
                "FILE INFORMATION",
                "FIRST FRAME",
                "RE-RECORD",
                "MOVE TO TRASH",
                "BACK",
            ],
            Page::New => &["START DEMO", "BACK"],
            Page::Replace => &["CANCEL", "START RETAKE"],
            Page::Confirm if self.in_trash => &["CANCEL", "RESTORE"],
            Page::Confirm => &["CANCEL", "CONFIRM TRASH"],
            Page::Recording => &["STOP AND SAVE"],
            Page::Stopped | Page::Error => &["HOME"],
            Page::Settings => &["CURSOR", "SLEEP", "BACK"],
            _ => &["BACK"],
        }
    }

    pub fn len(&self) -> usize {
        match self.page {
            Page::Files => self.count + 1,
            Page::Trash => self.trashed + 1,
            _ if !self.fields().is_empty() => self.fields().len(),
            _ => self.items().len(),
        }
    }

    pub(super) fn item(&self, i: usize) -> &str {
        if matches!(self.page, Page::Files | Page::Trash) && i > 0 {
            self.window[i - self.first_visible()].text()
        } else {
            self.items()[i]
        }
    }

    pub fn first_visible(&self) -> usize {
        self.row.saturating_sub(3)
    }

    pub fn sync_list<D: BlockDevice>(&mut self, sd: &Storage<'_, D>) {
        self.online = sd.root.is_some();
        self.count = sd.catalog.count;
        self.trashed = sd.catalog.trashed;
        if matches!(self.page, Page::Files | Page::Trash) {
            self.row = self.row.min(self.len() - 1);
            let list = sd.catalog.list(self.page == Page::Trash);
            let first = self.first_visible();
            for (i, name) in self.window.iter_mut().enumerate() {
                *name = (first + i)
                    .checked_sub(1)
                    .and_then(|idx| list.get(idx))
                    .copied()
                    .unwrap_or_default();
            }
        }
    }

    fn open(&mut self, page: Page, row: usize) {
        self.page = page;
        self.row = row;
    }

    pub fn fail(&mut self, error: &'static str) {
        self.error = error;
        self.open(Page::Error, 0);
    }

    pub fn select<D: BlockDevice>(&mut self, sd: &mut Storage<'_, D>, now: u64) -> Result<()> {
        match self.page {
            Page::Home => match self.row {
                0 => {
                    sd.scan()?;
                    self.output = sd.catalog.next_name()?;
                    self.retake = false;
                    self.open(Page::New, 0);
                }
                1 | 4 => {
                    sd.scan()?;
                    self.in_trash = self.row == 4;
                    let any = !sd.catalog.list(self.in_trash).is_empty();
                    self.open(
                        if self.in_trash {
                            Page::Trash
                        } else {
                            Page::Files
                        },
                        any as usize,
                    );
                }
                2 => self.open(Page::Diagnostics, 0),
                _ => self.open(Page::Settings, 0),
            },
            Page::Files | Page::Trash if self.row == 0 => {
                self.open(Page::Home, if self.in_trash { 4 } else { 1 })
            }
            Page::Files | Page::Trash => {
                self.saved_row = self.row;
                self.selected = self.window[self.row - self.first_visible()];
                if self.in_trash {
                    self.open(Page::Confirm, 0)
                } else {
                    self.info = sd.info(self.selected)?;
                    self.open(Page::File, 0)
                }
            }
            Page::File => match self.row {
                0 => {
                    self.totals = sd.totals(self.selected, &self.info)?;
                    self.open(Page::Info, 0);
                }
                1 => self.open(Page::Readback, 0),
                2 => {
                    self.output = sd.catalog.next_name()?;
                    self.retake = true;
                    self.open(Page::Replace, 0)
                }
                3 => self.open(Page::Confirm, 0),
                _ => self.open(Page::Files, self.saved_row),
            },
            Page::Confirm if self.row == 1 => {
                sd.trash(self.selected, self.in_trash)?;
                self.open(
                    if self.in_trash {
                        Page::Trash
                    } else {
                        Page::Files
                    },
                    self.saved_row,
                );
            }
            Page::Confirm if self.in_trash => self.open(Page::Trash, self.saved_row),
            Page::Confirm => self.open(Page::File, 3),
            Page::New if self.row == 1 => self.open(Page::Home, 0),
            Page::Replace if self.row == 0 => self.open(Page::File, 2),
            Page::New | Page::Replace => {
                sd.start(self.output)?;
                self.start_ms = now;
                self.open(Page::Recording, 0);
            }
            Page::Recording => {
                let elapsed = now.saturating_sub(self.start_ms);
                self.info = sd.stop(self.output, elapsed)?;
                self.elapsed_seconds = elapsed / 1000;
                self.frames = sd.frames;
                // Do not retire the original until the new file is closed and verified.
                if self.retake {
                    sd.trash(self.selected, false)
                        .map_err(|_| "CHECK BOTH FILES")?
                }
                self.open(Page::Stopped, 0);
            }
            Page::Stopped | Page::Error => self.open(Page::Home, 0),
            Page::Info => self.open(Page::File, 0),
            Page::Readback => {
                self.frame_row = self.row;
                match self.fields()[self.row] {
                    Field::Imu(i) => self.open(Page::Imu(i), 0),
                    Field::Pressure => self.open(Page::Pressure, 0),
                    _ => self.open(Page::File, 1),
                }
            }
            Page::Imu(_) | Page::Pressure => self.open(Page::Readback, self.frame_row),
            Page::Diagnostics => self.open(Page::Home, 2),
            Page::Settings => match self.row {
                0 => self.invert = !self.invert,
                1 => self.short_sleep = !self.short_sleep,
                _ => self.open(Page::Home, 3),
            },
        }
        Ok(())
    }
}

pub const PREV: u8 = 1;
pub const NEXT: u8 = 2;
const BOTH: u8 = PREV | NEXT;

#[derive(Default)]
pub struct Navigation {
    pub target: Menu,
    raw: u8,
    changed_ms: u64,
    stable: u8,
    gesture: u8,
    select_queued: bool,
}

impl Navigation {
    // Return one event on release. The buttons can be pressed in either order
    // and held as long as needed, provided both are down together for 20 ms.
    pub fn sample(&mut self, now: u64, keys: u8) -> Option<u8> {
        if keys != self.raw {
            self.raw = keys;
            self.changed_ms = now;
        }
        if now - self.changed_ms < 20 || keys == self.stable {
            return None;
        }
        self.stable = keys;
        if keys == 0 {
            return Some(core::mem::take(&mut self.gesture));
        }
        if self.gesture == 0 || keys == BOTH {
            self.gesture = keys;
        }
        None
    }

    pub fn apply(&mut self, action: u8, visible_page: Page) {
        // Do not let a second chord activate a control on an unseen page.
        self.select_queued = action == BOTH && self.target.page == visible_page;
        match action {
            PREV => self.target.row = self.target.row.saturating_sub(1),
            NEXT => self.target.row = (self.target.row + 1).min(self.target.len() - 1),
            _ => {}
        }
    }

    pub fn settle(&mut self, shown: &Menu) -> bool {
        // Navigation cancels a queued Select. Wait until its row has actually
        // been drawn before entering it, even when waking from deep sleep.
        if self.select_queued && *shown == self.target && self.raw == 0 && self.stable == 0 {
            self.select_queued = false;
            return true;
        }
        false
    }
}
