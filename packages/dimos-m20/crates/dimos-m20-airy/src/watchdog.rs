// Copyright 2026 Dimensional Inc.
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

//! No-scan watchdog: a silent Airy is rebooted (`POST /soft_reset`), then power-cycled by whoever switches its power.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

/// Reboots one lidar; the module's is [`HttpReboot`], the tests' a fake.
pub trait Reboot: Send {
    fn reboot(&self) -> Result<(), String>;
}

/// Power-cycles one lidar: the module's publishes "<frame_id> cycle" on `lidar_command`, the tests' a fake.
pub trait PowerCycle: Send {
    fn power_cycle(&self) -> Result<(), String>;
}

/// The Airy web UI's reset (the request its Firmware_Update page sends after an upload): one lidar, no power rail.
pub struct HttpReboot {
    pub lidar_ip: Ipv4Addr,
    pub timeout: Duration,
}

impl Reboot for HttpReboot {
    fn reboot(&self) -> Result<(), String> {
        post_soft_reset(SocketAddr::from((self.lidar_ip, 80)), Some(self.timeout))
    }
}

/// POSTs the reset to `addr`; `timeout` None waits as long as it takes.
fn post_soft_reset(addr: SocketAddr, timeout: Option<Duration>) -> Result<(), String> {
    let connected = match timeout {
        Some(limit) => TcpStream::connect_timeout(&addr, limit),
        None => TcpStream::connect(addr),
    };
    let mut stream = connected.map_err(|e| format!("connect {addr}: {e}"))?;
    stream
        .set_read_timeout(timeout)
        .map_err(|e| e.to_string())?;
    stream
        .set_write_timeout(timeout)
        .map_err(|e| e.to_string())?;
    let request = format!(
        "POST /soft_reset HTTP/1.1\r\nHost: {}\r\nContent-Type: application/x-www-form-urlencoded\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
        addr.ip()
    );
    stream
        .write_all(request.as_bytes())
        .map_err(|e| format!("send to {addr}: {e}"))?;
    let mut reply = [0u8; 64];
    // a lidar that resets before answering closes the connection: the request was still taken
    let n = stream.read(&mut reply).unwrap_or(0);
    let status = String::from_utf8_lossy(reply.get(..n).unwrap_or_default());
    match status.split_whitespace().nth(1) {
        None => Ok(()),
        Some(code) if code.starts_with('2') || code.starts_with('3') => Ok(()),
        Some(code) => Err(format!("{addr} answered HTTP {code}")),
    }
}

/// When to reboot, in seconds (see the Python AiryConfig for what each means).
#[derive(Debug, Clone, Copy)]
pub struct Policy {
    pub no_scan_s: f64,
    pub startup_grace_s: f64,
    pub backoff_s: f64,
    pub max_attempts: u32,
    /// After the last reboot: power cycles, the first power_cycle_backoff_s after it, doubling.
    pub power_cycle_backoff_s: f64,
    pub power_cycle_max_attempts: u32,
}

/// The watchdog's decisions, separate from the clock and the lidar so the tests can drive it.
pub struct Watchdog {
    policy: Policy,
    started: Instant,
    scans_seen: u64,
    last_scan: Option<Instant>,
    attempts: u32,
    last_reboot: Option<Instant>,
    gave_up: bool,
}

#[derive(Debug, PartialEq)]
pub enum Event {
    /// Reboot now; `quiet_s` since the last scan (or since start).
    Reboot { attempt: u32, quiet_s: f64 },
    /// The reboots didn't help: power-cycle now (`attempt` counts power cycles alone).
    PowerCycle { attempt: u32, quiet_s: f64 },
    /// Scans came back after `attempts` reboots and power cycles.
    Recovered { attempts: u32 },
    /// The last allowed reboot or power cycle went by without scans.
    GiveUp { attempts: u32 },
}

impl Watchdog {
    pub fn new(policy: Policy, started: Instant) -> Self {
        Watchdog {
            policy,
            started,
            scans_seen: 0,
            last_scan: None,
            attempts: 0,
            last_reboot: None,
            gave_up: false,
        }
    }

    /// When the next reboot or power cycle is due, or None while it has given up (only a sweep wakes it then).
    pub fn next_due(&self) -> Option<Instant> {
        (self.policy.no_scan_s > 0.0 && !self.gave_up).then(|| self.due())
    }

    fn due(&self) -> Instant {
        let secs = Duration::from_secs_f64;
        let mut due = match self.last_scan {
            Some(t) => t + secs(self.policy.no_scan_s),
            None => self.started + secs(self.policy.startup_grace_s.max(self.policy.no_scan_s)),
        };
        if let Some(t) = self.last_reboot {
            // doubles each attempt: 1x, 2x, 4x backoff_s (then the same for power cycles)
            let reboots = self.policy.max_attempts;
            let (base, nth) = if self.attempts <= reboots {
                (self.policy.backoff_s, self.attempts)
            } else {
                (self.policy.power_cycle_backoff_s, self.attempts - reboots)
            };
            let wait = base * f64::from(1u32.checked_shl(nth - 1).unwrap_or(u32::MAX));
            due = due.max(t + secs(wait));
        }
        due
    }

    /// `scans` is the sensor's running count of decoded sweeps.
    pub fn poll(&mut self, now: Instant, scans: u64) -> Option<Event> {
        if self.policy.no_scan_s <= 0.0 {
            return None;
        }
        if scans != self.scans_seen {
            self.scans_seen = scans;
            self.last_scan = Some(now);
            let attempts = std::mem::take(&mut self.attempts);
            self.last_reboot = None;
            self.gave_up = false;
            return (attempts > 0).then_some(Event::Recovered { attempts });
        }
        let due = self.due();
        if now < due || self.gave_up {
            return None;
        }
        let reboots = self.policy.max_attempts;
        if self.attempts >= reboots.saturating_add(self.policy.power_cycle_max_attempts) {
            self.gave_up = true;
            return Some(Event::GiveUp {
                attempts: self.attempts,
            });
        }
        self.attempts += 1;
        self.last_reboot = Some(now);
        let quiet_s = now
            .duration_since(self.last_scan.unwrap_or(self.started))
            .as_secs_f64();
        Some(if self.attempts <= reboots {
            Event::Reboot {
                attempt: self.attempts,
                quiet_s,
            }
        } else {
            Event::PowerCycle {
                attempt: self.attempts - reboots,
                quiet_s,
            }
        })
    }
}

/// Wakes on each sweep (a message on `sweeps`) or when a reboot is due, until `sweeps` disconnects, rebooting then power-cycling as the policy says; logs every step.
pub fn run(
    policy: Policy,
    scans: impl Fn() -> u64,
    reboot: Box<dyn Reboot>,
    power_cycle: Box<dyn PowerCycle>,
    label: String,
    sweeps: Receiver<()>,
) {
    let mut watchdog = Watchdog::new(policy, Instant::now());
    loop {
        match watchdog.poll(Instant::now(), scans()) {
            Some(Event::Reboot { attempt, quiet_s }) => {
                tracing::warn!(lidar = %label, attempt, max = policy.max_attempts, quiet_s = format!("{quiet_s:.1}"),
                    "no airy scans: rebooting the lidar (POST /soft_reset)");
                if let Err(error) = reboot.reboot() {
                    tracing::error!(lidar = %label, attempt, %error, "airy reboot request failed");
                }
            }
            Some(Event::PowerCycle { attempt, quiet_s }) => {
                tracing::warn!(lidar = %label, attempt, max = policy.power_cycle_max_attempts, quiet_s = format!("{quiet_s:.1}"),
                    "no airy scans after its reboots: power-cycling the lidar");
                if let Err(error) = power_cycle.power_cycle() {
                    tracing::error!(lidar = %label, attempt, %error, "airy power-cycle request failed");
                }
            }
            Some(Event::Recovered { attempts }) => {
                tracing::info!(lidar = %label, attempts, "airy scans are back after reboot / power cycle");
            }
            Some(Event::GiveUp { attempts }) => {
                tracing::error!(lidar = %label, attempts,
                    "airy still sends no scans after the last allowed reboot / power cycle; the watchdog waits for scans before trying again");
            }
            None => {}
        }
        let woke = match watchdog.next_due() {
            Some(due) => sweeps.recv_timeout(due.saturating_duration_since(Instant::now())),
            None => sweeps.recv().map_err(|_| RecvTimeoutError::Disconnected),
        };
        if woke == Err(RecvTimeoutError::Disconnected) {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    const POLICY: Policy = Policy {
        no_scan_s: 10.0,
        startup_grace_s: 60.0,
        backoff_s: 60.0,
        max_attempts: 3,
        power_cycle_backoff_s: 0.0,
        power_cycle_max_attempts: 0,
    };

    fn at(start: Instant, s: f64) -> Instant {
        start + Duration::from_secs_f64(s)
    }

    #[test]
    fn startup_waits_for_its_grace_not_no_scan_s() {
        let t0 = Instant::now();
        let mut w = Watchdog::new(POLICY, t0);
        assert_eq!(w.poll(at(t0, 11.0), 0), None);
        assert_eq!(w.poll(at(t0, 59.9), 0), None);
        assert!(matches!(
            w.poll(at(t0, 60.0), 0),
            Some(Event::Reboot { attempt: 1, .. })
        ));
    }

    #[test]
    fn steady_scans_never_reboot() {
        let t0 = Instant::now();
        let mut w = Watchdog::new(POLICY, t0);
        for i in 1..2000u64 {
            assert_eq!(w.poll(at(t0, i as f64 * 0.1), i), None);
        }
    }

    #[test]
    fn silence_after_scans_reboots_after_no_scan_s() {
        let t0 = Instant::now();
        let mut w = Watchdog::new(POLICY, t0);
        assert_eq!(w.poll(at(t0, 1.0), 5), None);
        assert_eq!(w.poll(at(t0, 10.9), 5), None);
        let Some(Event::Reboot {
            attempt: 1,
            quiet_s,
        }) = w.poll(at(t0, 11.0), 5)
        else {
            panic!()
        };
        assert!((quiet_s - 10.0).abs() < 1e-6);
    }

    #[test]
    fn backoff_doubles_then_gives_up_once() {
        let t0 = Instant::now();
        let mut w = Watchdog::new(POLICY, t0);
        assert_eq!(w.poll(at(t0, 1.0), 1), None);
        assert!(matches!(
            w.poll(at(t0, 11.0), 1),
            Some(Event::Reboot { attempt: 1, .. })
        ));
        assert_eq!(w.poll(at(t0, 70.9), 1), None);
        assert!(matches!(
            w.poll(at(t0, 71.0), 1),
            Some(Event::Reboot { attempt: 2, .. })
        ));
        assert_eq!(w.poll(at(t0, 190.9), 1), None);
        assert!(matches!(
            w.poll(at(t0, 191.0), 1),
            Some(Event::Reboot { attempt: 3, .. })
        ));
        assert_eq!(w.poll(at(t0, 430.9), 1), None);
        assert_eq!(
            w.poll(at(t0, 431.0), 1),
            Some(Event::GiveUp { attempts: 3 })
        );
        assert_eq!(w.poll(at(t0, 10_000.0), 1), None);
    }

    #[test]
    fn scans_back_reset_the_attempts() {
        let t0 = Instant::now();
        let mut w = Watchdog::new(POLICY, t0);
        assert!(matches!(
            w.poll(at(t0, 60.0), 0),
            Some(Event::Reboot { attempt: 1, .. })
        ));
        assert_eq!(
            w.poll(at(t0, 90.0), 1),
            Some(Event::Recovered { attempts: 1 })
        );
        assert_eq!(w.poll(at(t0, 99.0), 1), None);
        // a later outage starts again at attempt 1, after no_scan_s
        assert!(matches!(
            w.poll(at(t0, 100.0), 1),
            Some(Event::Reboot { attempt: 1, .. })
        ));
    }

    #[test]
    fn zero_no_scan_s_is_off() {
        let t0 = Instant::now();
        let mut w = Watchdog::new(
            Policy {
                no_scan_s: 0.0,
                ..POLICY
            },
            t0,
        );
        assert_eq!(w.poll(at(t0, 1e6), 0), None);
    }

    struct Fake(Arc<Mutex<u32>>);
    impl Reboot for Fake {
        fn reboot(&self) -> Result<(), String> {
            *self.0.lock().unwrap() += 1;
            Err("fake".into())
        }
    }

    #[test]
    fn run_reboots_through_the_backend_and_stops_on_disconnect() {
        let calls = Arc::new(Mutex::new(0));
        let (tx, rx) = std::sync::mpsc::channel();
        let policy = Policy {
            no_scan_s: 0.02,
            startup_grace_s: 0.02,
            backoff_s: 0.02,
            max_attempts: 2,
            power_cycle_backoff_s: 0.02,
            power_cycle_max_attempts: 1,
        };
        let fake = Box::new(Fake(calls.clone()));
        let (cycled, cycle_seen) = std::sync::mpsc::channel();
        let fake_cycle = Box::new(FakeCycle(cycled));
        let thread =
            std::thread::spawn(move || run(policy, || 0, fake, fake_cycle, "test".into(), rx));
        // the power cycle comes only once both reboots are spent (a failed request still counts as an attempt)
        cycle_seen.recv().unwrap();
        assert_eq!(*calls.lock().unwrap(), 2);
        drop(tx);
        thread.join().unwrap();
        assert_eq!(*calls.lock().unwrap(), 2);
        assert!(
            cycle_seen.try_recv().is_err(),
            "one power cycle, then it gives up"
        );
    }

    struct FakeCycle(std::sync::mpsc::Sender<()>);
    impl PowerCycle for FakeCycle {
        fn power_cycle(&self) -> Result<(), String> {
            self.0.send(()).unwrap();
            Ok(())
        }
    }

    #[test]
    fn reboots_then_power_cycles_with_their_own_backoff_then_gives_up() {
        let t0 = Instant::now();
        let policy = Policy {
            max_attempts: 2,
            power_cycle_backoff_s: 30.0,
            power_cycle_max_attempts: 2,
            ..POLICY
        };
        let mut w = Watchdog::new(policy, t0);
        assert_eq!(w.poll(at(t0, 1.0), 1), None);
        assert!(matches!(
            w.poll(at(t0, 11.0), 1),
            Some(Event::Reboot { attempt: 1, .. })
        ));
        assert!(matches!(
            w.poll(at(t0, 71.0), 1),
            Some(Event::Reboot { attempt: 2, .. })
        ));
        // the first power cycle waits out the last reboot's backoff (2 x 60 s)
        assert_eq!(w.poll(at(t0, 190.9), 1), None);
        assert!(matches!(
            w.poll(at(t0, 191.0), 1),
            Some(Event::PowerCycle { attempt: 1, .. })
        ));
        assert_eq!(w.poll(at(t0, 220.9), 1), None);
        assert!(matches!(
            w.poll(at(t0, 221.0), 1),
            Some(Event::PowerCycle { attempt: 2, .. })
        ));
        assert_eq!(w.poll(at(t0, 280.9), 1), None);
        assert_eq!(
            w.poll(at(t0, 281.0), 1),
            Some(Event::GiveUp { attempts: 4 })
        );
        // sweeps back: counted over both kinds
        assert_eq!(
            w.poll(at(t0, 300.0), 2),
            Some(Event::Recovered { attempts: 4 })
        );
    }

    #[test]
    fn no_power_cycles_without_power_cycle_max_attempts() {
        let t0 = Instant::now();
        let mut w = Watchdog::new(
            Policy {
                max_attempts: 1,
                ..POLICY
            },
            t0,
        );
        assert_eq!(w.poll(at(t0, 1.0), 1), None);
        assert!(matches!(
            w.poll(at(t0, 11.0), 1),
            Some(Event::Reboot { attempt: 1, .. })
        ));
        assert_eq!(w.poll(at(t0, 71.0), 1), Some(Event::GiveUp { attempts: 1 }));
    }

    #[test]
    fn http_reboot_posts_soft_reset() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = std::thread::spawn(move || {
            let (mut conn, _) = listener.accept().unwrap();
            let mut buf = [0u8; 512];
            let n = conn.read(&mut buf).unwrap();
            conn.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")
                .unwrap();
            String::from_utf8_lossy(&buf[..n]).to_string()
        });
        // HttpReboot always uses port 80, so exercise the same request against the test port
        let result = super::post_soft_reset(SocketAddr::from((Ipv4Addr::LOCALHOST, port)), None);
        assert_eq!(result, Ok(()));
        let request = server.join().unwrap();
        assert!(
            request.starts_with("POST /soft_reset HTTP/1.1\r\n"),
            "{request}"
        );
        assert!(request.contains("Content-Length: 0\r\n"));
    }
}
