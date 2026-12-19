# mc6821-pia

A `no_std`, CPU-agnostic Rust emulator for the **Motorola MC6821 / MC6820 PIA** (Peripheral Interface Adapter).

## Features

- `#![no_std]` with zero default dependencies (compatible with `mc6809-core`, `mc6801-core`, or any 68xx system)
- Side-effect-free `peek` alongside `read`, `write`, and `reset`
- Strict change-detected `Outputs` returned from mutating operations (`#[must_use]`, `Copy`, `Eq`)
- Direct `const fn` getters for output levels, registers, and interrupt states
- Optional `mc68xx-bus` feature providing `PiaDevice`, an `mc68xx_bus::BusDevice` adapter with configurable `BusSignals` routing

## Register Map (`RS1:RS0`)

| `reg & 0x03` | `CRA.2` / `CRB.2` | Register |
|---|---|---|
| `0` | `0` | `DDRA` (Data Direction A) |
| `0` | `1` | `PRA` / `ORA` (Peripheral / Output Data A) |
| `1` | — | `CRA` (Control Register A) |
| `2` | `0` | `DDRB` (Data Direction B) |
| `2` | `1` | `PRB` / `ORB` (Peripheral / Output Data B) |
| `3` | — | `CRB` (Control Register B) |

## Quick Start

Add the standalone PIA to your `Cargo.toml`.

```toml
[dependencies]
mc6821-pia = "0.1"
```

```rust
use mc6821_pia::{Pia6821, PortOutput};

let mut pia = Pia6821::new();

// Configure Port A upper nibble as outputs, lower nibble as inputs.
let _ = pia.write(1, 0x00); // select DDRA
let out = pia.write(0, 0xF0);
assert_eq!(out.port_a, Some(PortOutput { value: 0x0F, ddr: 0xF0 }));

// Drive upper nibble to 0xA; lower nibble floats high via internal pull-ups.
let _ = pia.write(1, 0x04); // select PRA/ORA
let out = pia.write(0, 0xA0);
assert_eq!(out.port_a, Some(PortOutput { value: 0xAF, ddr: 0xF0 }));

// Only actively driven pins contribute to the high and low masks.
let pins = pia.port_a_output();
assert_eq!(pins.driven_high(), 0xA0);
assert_eq!(pins.driven_low(), 0x50);
assert_eq!(pins.output_mask(), 0xF0);
assert_eq!(pins.input_mask(), 0x0F);

// External peripheral drives lower nibble low/high.
pia.set_port_a_input(0x05);
let (val, _) = pia.read(0);
assert_eq!(val, 0xA5);
```

## Timing & Electrical Model

- **Instruction-level timing**: Register accesses and `Cx1`/`Cx2` transitions take effect immediately rather than across sub-cycle E-clock phases. E-strobe mode (`bits 5:3 = 101`) is surfaced as an atomic `ControlOutput::PulseLow` event.
- **Port A vs. Port B**: Port A has internal pull-ups on input pins and samples physical pin levels on CPU reads—even for output pins (use `set_port_a_external_low` to model external open-collector or heavy loads pulling high outputs low). Port B has high-impedance inputs and reads its internal `ORB` latch directly for output pins.
- **CB2 handshake ordering**: Follows the MC6821 datasheet wording (`CB2` restores high on the active `CB1` edge; a subsequent `ORB` write strobe is suppressed while `IRQB1` remains set).

## Optional `mc68xx-bus` Integration

To use the adapter, enable the `mc68xx-bus` feature and add the bus crate
as a direct dependency. The bus requires `std`.

```toml
[dependencies]
mc6821-pia = { version = "0.1", features = ["mc68xx-bus"] }
mc68xx-bus = "0.1"
```

This example maps the PIA at `0x8000..=0x8003`, routes IRQA to IRQ and IRQB
to FIRQ, and shows how a Port A data read clears a pending interrupt.

```rust
use mc6821_pia::PiaDevice;
use mc68xx_bus::{BusError, BusSignals, MemoryMapBuilder};

fn main() -> Result<(), BusError> {
    let mut builder = MemoryMapBuilder::new();
    let pia_id = builder.device(
        0x8000..=0x8003,
        PiaDevice::new(BusSignals::IRQ, BusSignals::FIRQ),
    )?;
    let mut bus = builder.build();

    bus.write(0x8001, 0x05); // Select PRA and enable falling-edge CA1 interrupts.
    let _ = bus.device_mut(pia_id).pia_mut().set_ca1(false);
    assert_eq!(bus.tick_devices(0), BusSignals::IRQ);

    let _ = bus.read(0x8000);
    assert_eq!(bus.tick_devices(0), BusSignals::EMPTY);
    Ok(())
}
```

## License

Licensed under the Apache License, Version 2.0.
