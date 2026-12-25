//! A reflash of the emulated ECU from end to end, with a flasher of our own: the J2534
//! library, TCP, the emulated SM3 of the real program, the CAN bootstrap loader, a program
//! downloaded into the scratchpad and run on the emulated core, the flash command
//! sequences, and the image kept in a new file.

use std::io::Read;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};
use tc179x_j2534::device::{CAN, Device, Filter, Msg, PASS_FILTER};

/// Stops the program when the test ends, also when it fails.
struct Emulator(Child);

impl Drop for Emulator {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// A loader that waits for the flash and stores each (address, value) of the table after
/// it, then loops in place.
fn flasher(table: &[(u32, u32)]) -> Vec<u8> {
    const TABLE: u32 = 0x40;
    let movh_a = |a: u32, v: u32| a << 28 | v << 12 | 0x91;
    let bo = |op: u32, sub: u32, a: u32, b: u32, off: u32| {
        (off >> 6 & 15) << 28 | sub << 22 | (off & 63) << 16 | b << 12 | a << 8 | op
    };
    let lea = |a: u32, v: u32| {
        (v >> 6 & 15) << 28 | (v >> 10 & 63) << 22 | (v & 63) << 16 | a << 12 | a << 8 | 0xD9
    };
    let code = [
        movh_a(2, 0xD400),
        lea(2, TABLE),
        movh_a(4, 0),
        lea(4, table.len() as u32 - 1),
        movh_a(5, 0xF800),
        lea(5, 0x2010),                         // FLASH0_FSR
        bo(0x09, 0x24, 1, 5, 0),                // wait: LD.W D1, [A5]
        1 << 31 | 0x7FFE << 16 | 1 << 8 | 0x6F, // JNZ.T D1, 0 (PBUSY), wait
        bo(0x09, 0x06, 3, 2, 4),                // LD.A A3, [A2+]4
        bo(0x09, 0x04, 0, 2, 4),                // LD.W D0, [A2+]4
        bo(0x89, 0x24, 0, 3, 0),                // ST.W [A3], D0
        0x7FF6 << 16 | 4 << 12 | 0xFD,          // LOOP A4, wait
        0x0000_003C,                            // J .
    ];
    let mut image: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    image.resize(TABLE as usize, 0);
    for (a, v) in table {
        image.extend(a.to_le_bytes());
        image.extend(v.to_le_bytes());
    }
    image.resize(image.len().next_multiple_of(8), 0);
    image
}

/// The command cycles that erase the sector at `sector` and program one page in it.
fn reflash(sector: u32, page: u32, data: &[u8; 256]) -> Vec<(u32, u32)> {
    const F: u32 = 0xA000_0000;
    let mut t = vec![
        (F + 0x5554, 0xAA),
        (F + 0xAAA8, 0x55),
        (F + 0x5554, 0x80),
        (F + 0x5554, 0xAA),
        (F + 0xAAA8, 0x55),
        (F + sector, 0x30),
        (F + 0x5554, 0x50),
    ];
    for (i, w) in data.chunks(4).enumerate() {
        let w = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
        t.push((F + 0x55F0 + 4 * (i as u32 & 1), w));
    }
    t.extend([
        (F + 0x5554, 0xAA),
        (F + 0xAAA8, 0x55),
        (F + 0x5554, 0xA0),
        (F + page, 0xAA),
    ]);
    t
}

fn msg(id: u32, data: &[u8]) -> Msg {
    let mut d = id.to_be_bytes().to_vec();
    d.extend(data);
    Msg {
        protocol: CAN,
        data: d,
        ..Msg::default()
    }
}

/// Downloads `image` through the bootstrap loader; false when nobody acknowledges.
fn download(dev: &Device, ch: u32, image: &[u8]) -> bool {
    const ACK: u16 = 0x7E8;
    const DATA: u16 = 0x300;
    let _ = dev.read(ch, usize::MAX, Duration::ZERO);
    let mut init = vec![0x55, 0x55];
    for v in [ACK, (image.len() / 8) as u16, DATA] {
        init.extend(v.to_le_bytes());
    }
    let end = Instant::now() + Duration::from_secs(2);
    loop {
        dev.write(ch, &msg(0x555, &init)).unwrap();
        if let Some(m) = dev.read(ch, 1, Duration::from_millis(50)).0.first() {
            assert_eq!(m.data[..4], u32::from(ACK).to_be_bytes());
            break;
        }
        if Instant::now() > end {
            return false;
        }
    }
    for c in image.chunks(8) {
        dev.write(ch, &msg(u32::from(DATA), c)).unwrap();
    }
    true
}

fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let end = Instant::now() + Duration::from_secs(30);
    while !done() {
        assert!(Instant::now() < end, "{what}");
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[test]
fn a_tool_reflashes_the_ecu_through_the_bootstrap_loader() {
    let dir = std::env::temp_dir().join(format!("tc179x-flasher-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = |n: &str| dir.join(n).display().to_string();
    let original = vec![0x5Au8; 0x4_0000];
    std::fs::write(path("in.bin"), &original).unwrap();
    const PASSWORD: [u32; 2] = [0x1357_9BDF, 0x0246_8ACE];
    let words: Vec<u8> = PASSWORD.iter().flat_map(|w| w.to_le_bytes()).collect();
    std::fs::write(path("password.bin"), words).unwrap();
    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let args = |out: &str| {
        let (input, out, port) = (path("in.bin"), path(out), port.to_string());
        let mut c = Command::new(env!("CARGO_BIN_EXE_tc179x"));
        c.args(["sm3", "--flash", &input, "--bsl", "--flash-out", &out])
            .args(["--bind", "127.0.0.1", "--port", &port])
            .args(["--flash-password", &path("password.bin")])
            .args(["--timing", "perase=20000", "--timing", "pprogram=2000"])
            .stderr(Stdio::piped());
        c
    };
    let mut emulator = Emulator(args("out.bin").stderr(Stdio::null()).spawn().unwrap());
    let addr = format!("127.0.0.1:{port}");
    let mut dev = None;
    wait_for("the emulator listens", || {
        assert!(emulator.0.try_wait().unwrap().is_none(), "it ended");
        dev = Device::open(&addr, None).ok();
        dev.is_some()
    });
    let dev = dev.unwrap();
    let ch = dev.connect(CAN, 0, 500_000).unwrap();
    let all = Filter {
        kind: PASS_FILTER,
        mask: vec![0; 4],
        pattern: vec![0; 4],
        flow: vec![],
        tx_flags: 0,
    };
    dev.start_filter(ch, all).unwrap();

    let mut data = [0u8; 256];
    for (i, b) in data.iter_mut().enumerate() {
        *b = (i as u8) ^ 0xA5;
    }
    // Without the passwords the flash refuses; the next power-on starts clean.
    let locked = flasher(&reflash(0x2_0000, 0x2_0000, &data));
    assert!(download(&dev, ch, &locked), "the loader acknowledges");
    std::thread::sleep(Duration::from_millis(1500));
    let out = path("out.bin");
    assert!(!std::path::Path::new(&out).exists(), "nothing was written");
    dev.pin(15, 0xFFFF_FFFE).unwrap();
    let unlocked = |sector, page| {
        const F: u32 = 0xA000_0000;
        let mut t = vec![
            (F + 0x5554, 0xAA),
            (F + 0xAAA8, 0x55),
            (F + 0x553C, 0),
            (F + 0xAAA8, PASSWORD[0]),
            (F + 0xAAA8, PASSWORD[1]),
            (F + 0x5558, 0x08),
        ];
        t.extend(reflash(sector, page, &data));
        flasher(&t)
    };
    let image = unlocked(0x8000, 0x8100);
    assert!(download(&dev, ch, &image), "the loader acknowledges");
    wait_for("the flash is saved", || std::path::Path::new(&out).exists());
    let flashed = std::fs::read(&out).unwrap();
    assert_eq!(flashed.len(), 4 << 20);
    assert_eq!(flashed[..0x8000], original[..0x8000], "sectors before");
    assert!(flashed[0x8000..0x8100].iter().all(|&b| b == 0), "erased");
    assert_eq!(flashed[0x8100..0x8200], data, "programmed");
    assert!(flashed[0x8200..0xC000].iter().all(|&b| b == 0), "erased");
    assert_eq!(
        flashed[0xC000..0x4_0000],
        original[0xC000..],
        "after, and the sector refused without passwords"
    );

    // Off, nobody answers; on again, the loader does and the flash kept what it had.
    dev.pin(15, 0xFFFF_FFFF).unwrap();
    assert!(!download(&dev, ch, &image), "switched off");
    dev.pin(15, 0xFFFF_FFFE).unwrap();
    let second = unlocked(0x1_0000, 0x1_0000);
    assert!(download(&dev, ch, &second), "on again");
    let now = || std::fs::read(&out).unwrap_or_default();
    wait_for("the second write is saved", || {
        now().get(0x1_0000..0x1_0100) == Some(&data[..])
    });
    assert_eq!(
        now()[0x8100..0x8200],
        data,
        "the first write is still there"
    );
    assert_eq!(std::fs::read(path("in.bin")).unwrap(), original, "input");

    // A second run never overwrites what the first one kept.
    drop(emulator);
    let mut again = Emulator(args("out.bin").spawn().unwrap());
    assert!(!again.0.wait().unwrap().success());
    let mut why = String::new();
    again
        .0
        .stderr
        .take()
        .unwrap()
        .read_to_string(&mut why)
        .unwrap();
    assert!(why.contains("already exists"), "{why}");
    std::fs::remove_dir_all(&dir).unwrap();
}
