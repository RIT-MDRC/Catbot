use pi_foundation_config::{Error, load};
use std::path::Path;

fn main() -> Result<(), Error> {
    let base = Path::new("../../src/foundation/foundation");
    let hardware = base.join("pinconfig.json");
    let protocol = base.join("hardware_protocol.json");
    for path in [&hardware, &protocol] {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let config = load(&hardware, &protocol, None)?;
    println!("cargo:rerun-if-changed={}", config.dbc.display());
    Ok(())
}
