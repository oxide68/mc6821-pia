# mc6821-pia

A `no_std`, CPU-agnostic Rust emulator for the **Motorola MC6821 / MC6820 PIA** (Peripheral Interface Adapter).

## Features

- `#![no_std]` with zero default dependencies (compatible with `mc6809-core`, `mc6801-core`, or any 68xx system)
- Side-effect-free `peek` alongside `read`, `write`, and `reset`
- Strict change-detected `Outputs` returned from mutating operations (`#[must_use]`, `Copy`, `Eq`)
- Direct `const fn` inspection getters for all pin and interrupt states
- Optional `mc6809-bus` feature providing [`PiaDevice`], an `mc6809_bus::BusDevice` adapter with configurable `BusSignals` routing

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

```rust
use mc6821_pia::{ControlOutput, Pia6821, PortOutput};

let mut pia = Pia6821::new();

// Configure Port A upper nibble as outputs, lower nibble as inputs.
let _ = pia.write(1, 0x00); // select DDRA
let out = pia.write(0, 0xF0);
assert_eq!(out.port_a, Some(PortOutput { value: 0x0F, ddr: 0xF0 }));

// Drive upper nibble to 0xA; lower nibble floats high via internal pull-ups.
let _ = pia.write(1, 0x04); // select PRA/ORA
let out = pia.write(0, 0xA0);
assert_eq!(out.port_a, Some(PortOutput { value: 0xAF, ddr: 0xF0 }));

// External peripheral drives lower nibble low/high.
pia.set_port_a_input(0x05);
let (val, _) = pia.read(0);
assert_eq!(val, 0xA5);
```

## Timing & Electrical Model

- **Instruction-level timing**: Register accesses and `Cx1`/`Cx2` transitions take effect immediately rather than across sub-cycle E-clock phases. E-strobe mode (`bits 5:3 = 101`) is surfaced as an atomic `ControlOutput::PulseLow` event.
- **Port A vs. Port B**: Port A has internal pull-ups on input pins and samples physical pin levels on CPU reads—even for output pins (use `set_port_a_external_low` to model external open-collector or heavy loads pulling high outputs low). Port B has high-impedance inputs and reads its internal `ORB` latch directly for output pins.
- **CB2 handshake ordering**: Follows the MC6821 datasheet wording (`CB2` restores high on the active `CB1` edge; a subsequent `ORB` write strobe is suppressed while `IRQB1` remains set).

## Optional `mc6809-bus` Integration

Enable the `mc6809-bus` feature to mount a PIA directly on an `mc6809_bus::MemoryMap`:

```rust
use mc6809_bus::MemoryMapBuilder;
use mc6809_core::BusSignals;
use mc6821_pia::PiaDevice;

let mut builder = MemoryMapBuilder::new();
let pia_id = builder.device(
    0x8000..=0x8003,
    PiaDevice::new(BusSignals::IRQ, BusSignals::FIRQ),
)?;
```

## License

Licensed under the Apache License, Version 2.0.
