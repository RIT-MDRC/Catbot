//! Release-mode Rust side of the paired description benchmark.
use pi_contract::{
    description::{self, Result},
    profile_hardware,
};
use serde_json::{Value, json};
use std::{error::Error, fs, hint::black_box, path::Path, time::Instant};

fn measure(count: u32, operation: impl Fn() -> Result<Value>) -> Result<Value> {
    let output = operation()?;
    let start = Instant::now();
    for _ in 0..count {
        black_box(operation()?);
    }
    let elapsed = start.elapsed().as_nanos();
    Ok(json!({"result":output,"elapsed_ns":elapsed}))
}

fn main() -> std::result::Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or("missing profile path")?;
    let count = args.next().ok_or("missing count")?.parse::<u32>()?;
    if count == 0 {
        return Err("count must be positive".into());
    }
    let raw = fs::read_to_string(Path::new(&path))?;
    let profile = description::resolve_profile("", "", &raw)?;
    let base = json!({});
    let results = json!({
    "load": measure(count,||description::resolve_profile("","",black_box(&raw)))?,
    "hash": measure(count,||Ok(Value::String(description::profile_hash(black_box(&profile)))))?,
    "mapping":measure(count,||description::to_mapping(black_box(&profile)))?,
    "foundation":measure(count,||profile_hardware(&base,black_box(&profile)))?,
    });
    println!("{results}");
    Ok(())
}
