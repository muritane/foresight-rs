#[cfg(windows)]
mod windows_overlay;

#[cfg(windows)]
fn main() {
    if let Err(error) = windows_overlay::run() {
        eprintln!("Foresight: {error}");
        std::process::exit(1);
    }
}

#[cfg(not(windows))]
fn main() {
    eprintln!("The live N overlay currently requires Windows. Try cargo test or cargo run --example lab --features lab.");
}
