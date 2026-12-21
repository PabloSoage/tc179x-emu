//! The Android app's native side: the emulator's own window (`tc179x_app::gui`) in a
//! `NativeActivity`, with the activity's file picker behind [`tc179x_app::files`] and the
//! screen's insets (system bars, cut-out, keyboard) given to the window.
//!
//! Empty for every other system.

#[cfg(target_os = "android")]
mod app;
