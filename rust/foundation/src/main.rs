//! Configuration preflight only. Does not start a control loop or open devices.
use pi_foundation_config::load;
use std::{env, error::Error, path::Path};

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let [hardware, protocol, ..] = args.as_slice() else {
        return Err("expected HARDWARE.json PROTOCOL.json [PROFILE.json]".into());
    };
    if args.len() > 3 {
        return Err("unexpected extra argument".into());
    }
    let config = load(
        Path::new(hardware),
        Path::new(protocol),
        args.get(2).map(Path::new),
    )?;
    for axis in config.axes {
        println!(
            "{} {} {} {}",
            axis.name, axis.channel, axis.id, axis.profile
        );
    }
    Ok(())
}
