//! Talk UDS to a running `tc179x sm3` through the DLL's device, as a J2534 application
//! would: `cargo run -p j2534 --example uds -- 127.0.0.1:777 22F189 1003 3E00`.

use std::time::Duration;
use tc179x_j2534::device::*;

fn main() {
    let mut args = std::env::args().skip(1);
    let addr = args.next().unwrap_or_else(|| "127.0.0.1:777".into());
    let dev = Device::open(&addr, None).expect("an SM3 at that address");
    println!("battery {} mV", dev.battery_mv().unwrap());
    let ch = dev.connect(ISO15765, 0, 500_000).unwrap();
    dev.start_filter(
        ch,
        Filter {
            kind: FLOW_CONTROL_FILTER,
            mask: vec![0xFF; 4],
            pattern: vec![0, 0, 7, 0xE8],
            flow: vec![0, 0, 7, 0xE0],
            tx_flags: ISO15765_FRAME_PAD,
        },
    )
    .unwrap();
    for hex in args {
        let req: Vec<u8> = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).expect("hex"))
            .collect();
        let mut data = vec![0, 0, 7, 0xE0];
        data.extend(&req);
        dev.write(
            ch,
            &Msg {
                protocol: ISO15765,
                tx_flags: ISO15765_FRAME_PAD,
                data,
                ..Msg::default()
            },
        )
        .unwrap();
        // The answer, past a first-frame indication and any loopback.
        let mut answer = None;
        for _ in 0..4 {
            let (got, _) = dev.read(ch, 1, Duration::from_secs(2));
            match got.first() {
                Some(m) if m.data.len() > 4 && m.rx_status & ISO15765_FIRST_FRAME == 0 => {
                    answer = Some(m.data[4..].to_vec());
                    break;
                }
                Some(_) => continue,
                None => break,
            }
        }
        match answer {
            Some(a) => println!(
                "{hex} -> {}",
                a.iter()
                    .map(|b| format!("{b:02X}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            ),
            None => println!("{hex} -> no answer"),
        }
    }
}
