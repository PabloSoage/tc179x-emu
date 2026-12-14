//! An analogue front end on the other end of an MLI link.
//!
//! Some EDC17 boards measure part of their analogue inputs in a second chip that writes
//! its conversions into the TC1797's data RAM over MLI and then tells the firmware so with
//! a pipe-3 command. This device does that: once the TC1797 starts the link (it enables
//! the far end's automatic data mode, a pipe-2 command 1), it sends after `delay` cycles a
//! Copy Base Address frame and one 16-bit Write frame per channel into the table at
//! `base`, optionally bumps a 16-bit update counter at `counter`, and sends the `ready`
//! command on pipe 3. Then every `period` cycles it writes the table and bumps the counter
//! again.
//!
//! Which table, counter, command and channel values a given firmware expects is
//! firmware- and car-specific: they come from the command line (the private bench keeps
//! them), not from here. `[SUP]`: the conversions are fixed values; no read frames.

use tc1797::mli::{Frame, MliPeer};

/// Channels in the table.
pub const CHANNELS: usize = 16;

/// The front end's configuration.
#[derive(Clone, Debug)]
pub struct Config {
    /// Where the table goes in the TC1797's memory.
    pub base: u32,
    /// One raw conversion per channel (16 bits each).
    pub values: [u16; CHANNELS],
    /// A 16-bit counter bumped after every table update, if any.
    pub counter: Option<u32>,
    /// The pipe-3 command sent once the first table is in.
    pub ready: u8,
    /// Cycles from the link start to the first table.
    pub delay: u64,
    /// Cycles between table updates (0: only the first).
    pub period: u64,
}

/// The device.
#[derive(Debug)]
pub struct ExtAdc {
    cfg: Config,
    due: u64,
    started: bool,
    count: u16,
}

impl ExtAdc {
    /// A front end with configuration `cfg`, waiting for the link to start.
    #[must_use]
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            due: u64::MAX,
            started: false,
            count: 0,
        }
    }

    fn table(&self, out: &mut Vec<Frame>) {
        out.push(Frame::CopyBase {
            pipe: 0,
            base: self.cfg.base,
        });
        for (k, &v) in self.cfg.values.iter().enumerate() {
            out.push(Frame::Write {
                pipe: 0,
                offset: 2 * k as u32,
                value: u32::from(v),
                width: 2,
            });
        }
    }
}

impl MliPeer for ExtAdc {
    fn command(&mut self, pipe: u8, code: u8, now: u64) {
        if pipe == 2 && code == 1 && !self.started {
            self.started = true;
            self.due = now + self.cfg.delay;
        }
    }

    fn next_due(&self) -> u64 {
        self.due
    }

    fn poll(&mut self, now: u64) -> Vec<Frame> {
        let mut out = Vec::new();
        if now < self.due {
            return out;
        }
        let first = self.count == 0;
        self.table(&mut out);
        if let Some(c) = self.cfg.counter {
            self.count = self.count.wrapping_add(1);
            out.push(Frame::CopyBase { pipe: 1, base: c });
            out.push(Frame::Write {
                pipe: 1,
                offset: 0,
                value: u32::from(self.count),
                width: 2,
            });
        } else {
            self.count = 1;
        }
        if first {
            out.push(Frame::Command {
                pipe: 3,
                code: self.cfg.ready,
            });
        }
        self.due = if self.cfg.period > 0 {
            now + self.cfg.period
        } else {
            u64::MAX
        };
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> Config {
        Config {
            base: 0x1000,
            values: [0x800; CHANNELS],
            counter: Some(0x2000),
            ready: 0xA,
            delay: 50,
            period: 1000,
        }
    }

    #[test]
    fn the_first_table_follows_the_link_start_then_the_ready_command() {
        let mut d = ExtAdc::new(cfg());
        assert_eq!(d.next_due(), u64::MAX);
        d.command(1, 4, 10); // a pipe-1 command does not start it
        assert_eq!(d.next_due(), u64::MAX);
        d.command(2, 1, 10);
        assert_eq!(d.next_due(), 60);
        let f = d.poll(60);
        assert_eq!(
            f[0],
            Frame::CopyBase {
                pipe: 0,
                base: 0x1000
            }
        );
        assert_eq!(
            f.iter()
                .filter(|x| matches!(x, Frame::Write { pipe: 0, .. }))
                .count(),
            16
        );
        assert_eq!(f.last(), Some(&Frame::Command { pipe: 3, code: 0xA }));
        assert!(f.contains(&Frame::Write {
            pipe: 1,
            offset: 0,
            value: 1,
            width: 2
        }));
        assert_eq!(d.next_due(), 1060);
        // Later updates bump the counter and do not repeat the command.
        let f = d.poll(1060);
        assert!(f.contains(&Frame::Write {
            pipe: 1,
            offset: 0,
            value: 2,
            width: 2
        }));
        assert!(!f.iter().any(|x| matches!(x, Frame::Command { .. })));
    }
}
