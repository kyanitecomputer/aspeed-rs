//! Executor-free blocking drivers for ASPEED SoCs.
//!
//! Firmware that owns the SoC before any runtime exists (a reset-vector
//! bootblock, a library linked into foreign firmware) drives the hardware
//! through these cores. `embassy-aspeed` keeps the async wrappers.
//!
//! # Feature flags
//!
//! - `ast2400` — AST2400/AST1250 ARM926 main core (`aspeed-pac/ast2400-arm`)
//! - `ast2500` — AST2500 ARM1176 main core (`aspeed-pac/ast2500-arm`)
//! - `ast2600` — AST2600 Cortex-A7 main cores (`aspeed-pac/ast2600-arm`)
//!
//! One SoC feature at a time: the PAC exposes one chip.

#![no_std]

#[cfg(any(
    all(feature = "ast2400", feature = "ast2500"),
    all(feature = "ast2400", feature = "ast2600"),
    all(feature = "ast2500", feature = "ast2600"),
))]
compile_error!("aspeed-hal builds for one SoC: enable `ast2400`, `ast2500` or `ast2600`");

#[cfg(feature = "ast2400")]
pub mod ast2400;
#[cfg(feature = "ast2500")]
pub mod ast2500;
#[cfg(feature = "ast2600")]
pub mod ast2600;
#[cfg(any(feature = "ast2400", feature = "ast2500", feature = "ast2600"))]
pub mod fmc;
#[cfg(any(feature = "ast2400", feature = "ast2500", feature = "ast2600"))]
pub mod timer;
