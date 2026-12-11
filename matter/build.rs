fn main() {
    // The linker script with everything esp-hal, esp-radio and the bootloader need.
    println!("cargo:rustc-link-arg-bins=-Tlinkall.x");
}
