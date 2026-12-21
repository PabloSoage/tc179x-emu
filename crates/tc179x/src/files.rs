//! Choosing files, on the desktop and on Android.
//!
//! The window asks for a file with [`open`] or [`save`] and takes the answers with
//! [`take`] as it draws. On the desktop the system's dialog answers at once. On Android
//! the picker is another activity and answers later: the app's native side registers a
//! [`Backend`], which copies what the user chose into the app's own storage and answers
//! with [`chosen`], and copies what was written there out to where the user says
//! ([`written`]).

use std::path::PathBuf;
use std::sync::Mutex;

/// What a file is chosen for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    /// The program flash image.
    Flash,
    /// The data flash (EEPROM emulation) image.
    Eeprom,
    /// The A2L file.
    A2l,
    /// The native library `aot-compile` built.
    Native,
    /// A text file with the bench options.
    Options,
    /// An image to compare the calibration with.
    Compare,
    /// A plugin to install.
    Plugin,
    /// Where to write the flash with its changes.
    SaveFlash,
    /// Where to write a map as CSV.
    SaveCsv,
}

impl Purpose {
    /// Every purpose, in the order of [`Purpose::index`].
    pub const ALL: [Self; 9] = [
        Self::Flash,
        Self::Eeprom,
        Self::A2l,
        Self::Native,
        Self::Options,
        Self::Compare,
        Self::Plugin,
        Self::SaveFlash,
        Self::SaveCsv,
    ];

    /// A number for it, for passing through Java.
    pub fn index(self) -> usize {
        Self::ALL.iter().position(|&p| p == self).unwrap_or(0)
    }

    /// The dialog's title.
    #[cfg(not(target_os = "android"))]
    fn title(self) -> &'static str {
        match self {
            Self::Flash => "Flash",
            Self::Eeprom => "EEPROM",
            Self::A2l => "A2L",
            Self::Native => "Native library",
            Self::Options => "Bench options",
            Self::Compare => "An image to compare with",
            Self::Plugin => "A plugin",
            Self::SaveFlash => "Save the flash with the changes",
            Self::SaveCsv => "Save the map",
        }
    }

    /// The extensions its files have.
    #[cfg(not(target_os = "android"))]
    fn extensions(self) -> &'static [&'static str] {
        match self {
            Self::Flash | Self::Compare => &["bin", "hex", "ori"],
            Self::Eeprom => &["bin", "eep"],
            Self::A2l => &["a2l"],
            Self::Native => &["dll", "so"],
            Self::Options => &["txt", "args"],
            Self::Plugin => &["wasm"],
            Self::SaveFlash => &["bin"],
            Self::SaveCsv => &["csv"],
        }
    }
}

/// The picker of a platform whose answers come later.
pub trait Backend: Send {
    /// Asks the user for a file; [`chosen`] gives its copy when there is one.
    fn open(&self, purpose: Purpose);
    /// A path of the app's own to write a file called `name` to.
    fn scratch(&self, name: &str) -> PathBuf;
    /// Asks the user where to keep the file just written at `path`, and copies it there.
    fn export(&self, path: &std::path::Path);
}

static BACKEND: Mutex<Option<Box<dyn Backend>>> = Mutex::new(None);
static CHOSEN: Mutex<Queue> = Mutex::new(Queue(Vec::new()));

/// The files chosen and not yet taken.
struct Queue(Vec<(Purpose, PathBuf)>);

impl Queue {
    fn take(&mut self, wanted: &[Purpose]) -> Option<(Purpose, PathBuf)> {
        let i = self.0.iter().position(|(p, _)| wanted.contains(p))?;
        Some(self.0.remove(i))
    }
}

/// Uses `b` in place of the desktop's dialogs.
pub fn set_backend(b: Box<dyn Backend>) {
    *BACKEND.lock().expect("file backend") = Some(b);
}

/// The user chose this file for `purpose`.
pub fn chosen(purpose: Purpose, path: PathBuf) {
    CHOSEN.lock().expect("chosen files").0.push((purpose, path));
}

/// The next chosen file whose purpose is one of `wanted`.
pub fn take(wanted: &[Purpose]) -> Option<(Purpose, PathBuf)> {
    CHOSEN.lock().expect("chosen files").take(wanted)
}

/// Asks the user for a file to read.
pub fn open(purpose: Purpose) {
    if let Some(b) = BACKEND.lock().expect("file backend").as_ref() {
        b.open(purpose);
        return;
    }
    #[cfg(not(target_os = "android"))]
    if let Some(f) = rfd::FileDialog::new()
        .set_title(purpose.title())
        .add_filter(purpose.title(), purpose.extensions())
        .add_filter("Any file", &["*"])
        .pick_file()
    {
        chosen(purpose, f);
    }
}

/// Asks the user where to write a file, `name` by default. Whoever writes it calls
/// [`written`] when it is complete.
pub fn save(purpose: Purpose, name: &str) {
    if let Some(b) = BACKEND.lock().expect("file backend").as_ref() {
        chosen(purpose, b.scratch(name));
        return;
    }
    #[cfg(not(target_os = "android"))]
    if let Some(f) = rfd::FileDialog::new()
        .set_title(purpose.title())
        .set_file_name(name)
        .add_filter(purpose.title(), purpose.extensions())
        .save_file()
    {
        chosen(purpose, f);
    }
}

/// The file [`save`] gave the path of is written. True if the user is now being asked
/// where to keep it.
pub fn written(path: &std::path::Path) -> bool {
    match BACKEND.lock().expect("file backend").as_ref() {
        Some(b) => {
            b.export(path);
            true
        }
        None => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_chosen_file_goes_to_who_asked_for_it() {
        for (i, p) in Purpose::ALL.into_iter().enumerate() {
            assert_eq!(p.index(), i);
        }
        let mut q = Queue(vec![
            (Purpose::Native, "n.so".into()),
            (Purpose::Eeprom, "e.bin".into()),
        ]);
        assert_eq!(
            q.take(&[Purpose::Eeprom, Purpose::A2l]),
            Some((Purpose::Eeprom, "e.bin".into()))
        );
        assert_eq!(q.take(&[Purpose::Eeprom]), None);
        assert_eq!(
            q.take(&[Purpose::Native]),
            Some((Purpose::Native, "n.so".into()))
        );
    }
}
