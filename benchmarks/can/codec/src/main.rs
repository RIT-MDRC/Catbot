//! Compare the candidate codec against cantools and optionally replay on isolated Linux vcan.
#![forbid(unsafe_code)]
#[cfg(target_os = "linux")]
mod transport;
use std::{
    collections::{HashMap, HashSet},
    error::Error,
    io::{self, BufRead},
    path::Path,
};
type Vector = (u32, Vec<u8>, HashMap<String, f64>);

fn main() -> Result<(), Box<dyn Error>> {
    let path = std::env::args_os().nth(1).ok_or("expected DBC path")?;
    let parser = can_decode::Parser::from_dbc_file(Path::new(&path))?;
    #[cfg(target_os = "linux")]
    let pair = transport::Pair::open()?;
    let mut ids = HashSet::new();
    let mut count = 0;
    for line in io::stdin().lock().lines() {
        let (id, bytes, signals): Vector = serde_json::from_str(&line?)?;
        let decoded = parser
            .decode_msg(id, &bytes)
            .ok_or_else(|| format!("cannot decode {id}"))?;
        if signals.len() != decoded.signals.len() {
            return Err(format!("missing signals for {id}").into());
        }
        for (name, value) in &signals {
            let got = decoded
                .signals
                .get(name)
                .ok_or_else(|| format!("missing {id} {name}"))?
                .value
                .physical;
            if (got - value).abs() > 1e-12 || !got.is_finite() {
                return Err(format!("{id} {name}: expected {value}, got {got}").into());
            }
        }
        let encoded = parser
            .encode_msg(id, &signals)
            .ok_or_else(|| format!("cannot encode {id}"))?;
        if encoded != bytes {
            return Err(format!("{id}: expected {bytes:?}, got {encoded:?}").into());
        }
        #[cfg(target_os = "linux")]
        if let Some(bus) = &pair {
            bus.check(id, &encoded)?;
        }
        ids.insert(id);
        count += 1;
    }
    if ids.is_empty() || ids.len() != parser.msg_entries().len() {
        return Err("incomplete DBC coverage".into());
    }
    println!("Matched {count} vectors over {} DBC identifiers", ids.len());
    Ok(())
}
