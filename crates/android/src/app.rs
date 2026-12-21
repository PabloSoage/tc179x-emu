//! The entry point, the JNI calls in both directions and the window around the
//! emulator's.

// `#[unsafe(no_mangle)]` is how the system and the JVM find the entry points, and the
// activity comes from `AndroidApp` as a raw reference.
#![allow(unsafe_code)]

use eframe::egui;
use jni::errors::ThrowRuntimeExAndDefault;
use jni::objects::{JClass, JObject, JString, JValue};
use jni::refs::Global;
use jni::sys::jint;
use jni::{EnvUnowned, JavaVM, jni_sig, jni_str};
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use tc179x_app::files::{self, Backend, Purpose};
use tc179x_app::gui::{App, LoadForm};
use winit::platform::android::activity::AndroidApp;

/// The insets the activity last gave (left, top, right, bottom), in pixels.
static INSETS: Mutex<[i32; 4]> = Mutex::new([0; 4]);
/// The window, to wake it when the activity has something for it.
static WINDOW: Mutex<Option<egui::Context>> = Mutex::new(None);

fn wake() {
    if let Some(c) = WINDOW.lock().expect("window").as_ref() {
        c.request_repaint();
    }
}

/// Calls to `MainActivity`.
struct Activity(AndroidApp);

impl Activity {
    /// Runs `f` with the activity; a Java exception is printed to the log and dropped.
    fn with(&self, f: impl FnOnce(&mut jni::Env, &JObject) -> jni::errors::Result<()>) {
        // SAFETY: the VM pointer comes from the running activity's own glue.
        let vm = unsafe { JavaVM::from_raw(self.0.vm_as_ptr().cast()) };
        let r = vm.attach_current_thread(|env| -> jni::errors::Result<()> {
            let raw: jni::sys::jobject = self.0.activity_as_ptr().cast();
            // SAFETY: the reference is valid while `self.0` is alive.
            let activity = unsafe { env.as_cast_raw::<Global<JObject>>(&raw)? };
            let r = f(env, activity.as_ref());
            if env.exception_check() {
                env.exception_describe();
                env.exception_clear();
            }
            r
        });
        if let Err(e) = r {
            eprintln!("tc179x: {e}");
        }
    }

    fn to_background(&self) {
        self.with(|env, a| {
            env.call_method(
                a,
                jni_str!("moveTaskToBack"),
                jni_sig!("(Z)Z"),
                &[JValue::Bool(true)],
            )?;
            Ok(())
        });
    }
}

/// The activity's file picker: what is chosen is copied into the app's storage.
struct Picker {
    activity: Activity,
    /// Where files on their way out are written.
    out: PathBuf,
}

impl Backend for Picker {
    fn open(&self, purpose: Purpose) {
        let p = purpose.index() as jint;
        self.activity.with(|env, a| {
            env.call_method(a, jni_str!("pick"), jni_sig!("(I)V"), &[JValue::Int(p)])?;
            Ok(())
        });
    }

    fn scratch(&self, name: &str) -> PathBuf {
        let _ = std::fs::create_dir_all(&self.out);
        self.out.join(name.replace(['/', '\\'], "_"))
    }

    fn export(&self, path: &Path) {
        self.activity.with(|env, a| {
            let p = env.new_string(path.to_string_lossy())?;
            env.call_method(
                a,
                jni_str!("export"),
                jni_sig!("(Ljava/lang/String;)V"),
                &[JValue::Object(&p)],
            )?;
            Ok(())
        });
    }
}

/// A file the user picked for the purpose numbered `purpose` is at `path`.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_tc179x_MainActivity_picked<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    purpose: jint,
    path: JString<'l>,
) {
    env.with_env(|env| -> jni::errors::Result<()> {
        let path = path.try_to_string(env)?;
        if let Some(&p) = usize::try_from(purpose)
            .ok()
            .and_then(|i| Purpose::ALL.get(i))
        {
            files::chosen(p, path.into());
        }
        wake();
        Ok(())
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// What the system bars, the cut-out and the keyboard cover, in pixels.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_tc179x_MainActivity_insets<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    left: jint,
    top: jint,
    right: jint,
    bottom: jint,
) {
    env.with_env(|_| -> jni::errors::Result<()> {
        *INSETS.lock().expect("insets") = [left, top, right, bottom];
        wake();
        Ok(())
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// The emulator's window, inside the insets and with the back gesture.
struct Phone {
    app: App,
    activity: Activity,
}

impl eframe::App for Phone {
    fn raw_input_hook(&mut self, ctx: &egui::Context, raw: &mut egui::RawInput) {
        let ppp = ctx.pixels_per_point();
        let [l, t, r, b] = *INSETS.lock().expect("insets");
        raw.safe_area_insets = Some(egui::SafeAreaInsets(egui::epaint::MarginF32 {
            left: l as f32 / ppp,
            top: t as f32 / ppp,
            right: r as f32 / ppp,
            bottom: b as f32 / ppp,
        }));
    }

    fn ui(&mut self, root: &mut egui::Ui, _frame: &mut eframe::Frame) {
        if root.input(|i| i.key_pressed(egui::Key::BrowserBack)) && !self.app.back() {
            self.activity.to_background();
        }
        // The panels take all of the ui they are in: give them one inside the insets.
        let inside = egui::UiBuilder::new().max_rect(root.ctx().content_rect());
        root.scope_builder(inside, |ui| self.app.draw(ui));
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.app.quit();
    }
}

/// Runs the window until the activity ends.
#[unsafe(no_mangle)]
fn android_main(app: AndroidApp) {
    let data = app.internal_data_path().unwrap_or_default();
    // Plugins and their sources go to the app's own storage.
    // SAFETY: no other thread of this library runs yet.
    unsafe { std::env::set_var("HOME", &data) };
    let form = data.join("form.json");
    files::set_backend(Box::new(Picker {
        activity: Activity(app.clone()),
        out: data.join("out"),
    }));
    let window = App::loading(LoadForm::remembered(&form)).remembering(form);
    let options = eframe::NativeOptions {
        android_app: Some(app.clone()),
        ..Default::default()
    };
    let r = eframe::run_native(
        "tc179x",
        options,
        Box::new(move |cc| {
            // Fingers need larger targets than a mouse.
            cc.egui_ctx.all_styles_mut(|s| {
                s.spacing.interact_size.y = 36.0;
                s.spacing.button_padding = egui::vec2(10.0, 8.0);
                s.spacing.item_spacing.y = 6.0;
                s.spacing.slider_width = 180.0;
            });
            *WINDOW.lock().expect("window") = Some(cc.egui_ctx.clone());
            Ok(Box::new(Phone {
                app: window,
                activity: Activity(app),
            }))
        }),
    );
    if let Err(e) = r {
        eprintln!("tc179x: {e}");
    }
    // An event loop is created once per process: the next start gets a new one.
    std::process::exit(0);
}
