//! Linux telemetry runs off the executor thread.
use super::*;
use std::fs;

#[derive(Default)]
struct Sampler {
    total: Option<(u64, u64)>,
    process: Option<(u64, u64, f64)>,
    pid: u32,
}
fn number(text: &str) -> Result<u64, String> {
    text.parse().map_err(|_| "invalid counter".into())
}
fn read(path: &str) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))
}
impl Sampler {
    fn cpu(&mut self, h: &mut SupervisorHealth) -> Result<(), String> {
        let text = read("/proc/stat")?;
        let counters = text
            .lines()
            .next()
            .unwrap_or_default()
            .split_whitespace()
            .skip(1)
            .take(8)
            .map(number)
            .collect::<Result<Vec<_>, _>>()?;
        if counters.len() != 8 {
            return Err("incomplete CPU counters".into());
        }
        let total = counters.iter().sum::<u64>();
        let idle = counters[3] + counters[4];
        if let Some((t, i)) = self.total.replace((total, idle)) {
            if total > t && idle >= i {
                h.system_cpu_headroom_available = true;
                h.system_cpu_headroom_percent = 100. * (idle - i) as f64 / (total - t) as f64;
            }
        }
        Ok(())
    }
    fn foundation(&mut self, h: &mut SupervisorHealth) -> Result<(), String> {
        if self.pid == 0 {
            let ids: Vec<u32> = fs::read_dir("/proc")
                .map_err(|e| e.to_string())?
                .flatten()
                .filter_map(|entry| entry.file_name().to_str()?.parse().ok())
                .filter(|pid| {
                    read(&format!("/proc/{pid}/cmdline")).is_ok_and(|s| {
                        s.split('\0').any(|a| {
                            a == "foundation.main"
                                || a.ends_with("/foundation/main")
                                || a.ends_with("/foundation/foundation/main.py")
                        })
                    })
                })
                .collect();
            if ids.len() != 1 {
                return Err("Set foundation_pid: expected one Foundation process".into());
            }
            self.pid = ids[0];
        }
        let stat = read(&format!("/proc/{}/stat", self.pid))?;
        let fields: Vec<_> = stat
            .rsplit(')')
            .next()
            .unwrap_or_default()
            .split_whitespace()
            .collect();
        if fields.len() < 20 {
            return Err("short process stat".into());
        }
        let ticks = number(fields[11])? + number(fields[12])?;
        let start = number(fields[19])?;
        let now = h.sample_monotonic_seconds;
        if let Some((prev, old, at)) = self.process.replace((ticks, start, now)) {
            if old == start && ticks >= prev && now > at {
                h.foundation_cpu_available = true;
                h.foundation_cpu_percent_one_core = 100. * (ticks - prev) as f64
                    / rustix::param::clock_ticks_per_second() as f64
                    / (now - at);
            }
        }
        h.foundation_pid = self.pid;
        Ok(())
    }
    fn sample(&mut self, interface: &str) -> SupervisorHealth {
        let mut h = SupervisorHealth {
            available: true,
            sample_monotonic_seconds: now(),
            interface: interface.into(),
            cpu_count: std::thread::available_parallelism().map_or(0, |v| v.get() as u32),
            interface_state: "unknown".into(),
            policy_only_baseline_percent_one_core: 50.,
            baseline_source: "reported last-weekend policy-only measurement; approximate".into(),
            ..Default::default()
        };
        if let Err(e) = self.cpu(&mut h) {
            h.errors.push(format!("cpu: {e}"));
        }
        if let Err(e) = self.foundation(&mut h) {
            h.errors.push(format!("foundation: {e}"));
            self.pid = 0;
            self.process = None;
        }
        match read(&format!("/sys/class/net/{interface}/operstate")) {
            Ok(v) => h.interface_state = v.trim().into(),
            Err(e) => h.errors.push(format!("network: {e}")),
        }
        match read("/sys/class/thermal/thermal_zone0/temp").and_then(|v| {
            v.trim()
                .parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or("invalid temperature".into())
        }) {
            Ok(v) => {
                h.temperature_c = v / 1000.;
                h.temperature_available = true;
            }
            Err(e) => h.errors.push(format!("temperature: {e}")),
        }
        h
    }
}
pub fn start(
    interface: String,
    pid: u32,
    period: f64,
) -> std::sync::mpsc::Receiver<SupervisorHealth> {
    let (tx, rx) = std::sync::mpsc::sync_channel(1);
    std::thread::spawn(move || {
        let mut sampler = Sampler {
            pid,
            ..Default::default()
        };
        while tx.send(sampler.sample(&interface)).is_ok() {
            std::thread::sleep(Duration::from_secs_f64(period));
        }
    });
    rx
}
