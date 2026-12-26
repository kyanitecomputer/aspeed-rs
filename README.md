# aspeed-rs

Rust drivers for the small processors in ASPEED's management controllers, the ones that boot
the chip or watch over it. They are `no_std` and async, on
[Embassy](https://embassy.dev). For the main Arm cores see [aspeed-go](https://github.com/kyanitecomputer/aspeed-go).

> **Experimental.** Expect breaking changes.

## Chips

Enable exactly one feature of `embassy-aspeed`:

| Feature | Processor | Drivers |
|---|---|---|
| `ast1060` | AST1060, Cortex-M4F | UART, GPIO, serial GPIO, I2C, I3C, SPI flash, SPI and I2C filters, ADC, timer, watchdog, hashing, RSA, ECDSA, random numbers |
| `ast2600-ssp` | AST2600 SSP, Cortex-M3 | UART, GPIO, I2C, ADC, PWM and fan speed, timer, watchdog, hashing, mailbox to the main cores |
| `ast2700-bootmcu` | AST2700 BootMCU, RV32IMC | UART, SPI flash, DRAM training, die-to-die link, Caliptra, OTP, eMMC and DisplayPort bring-up, start of the other cores |

The SSP and TSP cores of the AST2700 are not supported yet.

## Use it

```rust
#![no_std]
#![no_main]

use embassy_aspeed as hal;
use embassy_executor::Spawner;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    hal::init(hal::Config::default());
    let mut uart = hal::uart::Uart::new_uart11();
    uart.write_all(b"Hello from AST2600 SSP!\r\n").await.unwrap();
}
```

This repository has only the library. Complete firmware is in
[mcu-runtime](https://github.com/kyanitecomputer/mcu-runtime), the register definitions come from
[aspeed-data](https://github.com/kyanitecomputer/aspeed-data).

## Build it

You need [Dagger](https://dagger.io). To use a local checkout of the register definitions, add
`--aspeed-data ../aspeed-data`.

```sh
dagger call check   # compile for every chip
dagger call test    # unit tests on the host
dagger call ci      # everything CI runs
```

Without Dagger, Cargo expects aspeed-data to be checked out next to this repository.

## Contributing

The [contributing guide](https://github.com/kyanitecomputer/.github/blob/main/CONTRIBUTING.md) applies to all Kyanite repositories.
Working with an LLM? [AGENTS.md](AGENTS.md) is written for it, and
[Using LLMs](https://github.com/kyanitecomputer/.github/blob/main/CONTRIBUTING.md#using-llms) has the
rules. Please report vulnerabilities [in private](https://github.com/kyanitecomputer/.github/blob/main/SECURITY.md).

## License

[Apache-2.0](LICENSE-APACHE) or [MIT](LICENSE-MIT), at your option.
