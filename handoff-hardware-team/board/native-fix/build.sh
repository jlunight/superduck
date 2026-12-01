#!/bin/sh
# Usage: sh native-fix/build.sh /absolute/path/to/prepared/microduck
# The output stays in target/: replacing board/robotd is a separate, reviewed step.
set -eu
cd "${1:?prepared microduck source directory required}"
cargo test --locked -p rustypot --lib
if [ -n "${BOARD_SYSROOT_LIB:-}" ]; then
    # ARM64 glibc link libraries from the target; no runtime rpath is added.
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER="${CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER:-aarch64-linux-gnu-gcc}"
    export CC_aarch64_unknown_linux_gnu="${CC_aarch64_unknown_linux_gnu:-aarch64-linux-gnu-gcc}"
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_RUSTFLAGS="-L native=$BOARD_SYSROOT_LIB -C link-arg=-Wl,-rpath-link,$BOARD_SYSROOT_LIB"
    cargo build --locked --release --target aarch64-unknown-linux-gnu -p robotd --bin robotd
else
    # Original project's cross-build path: cargo-zigbuild + Zig, glibc >= 2.31.
    cargo zigbuild --locked --release --target aarch64-unknown-linux-gnu.2.31 -p robotd --bin robotd
fi
