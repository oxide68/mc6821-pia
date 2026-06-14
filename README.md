# mc6821-pia

A Rust emulation library for the **Motorola MC6821 / MC6820 PIA**
(Peripheral Interface Adapter), written for use inside hardware emulators.

## Overview

The 6821 PIA provides two independent 8-bit bidirectional I/O ports (A and B).
Each port has:

- A **data register** (PDR) — the actual pin values
- A **data direction register** (DDR) — configures each pin as input (0) or output (1)
- A **control register** (CR) — interrupt enable, edge selection, Cx2 mode
- Two **control pins** — Cx1 (interrupt input only) and Cx2 (interrupt input *or* output)

The four internal registers are addressed via two Register Select pins (RS0/RS1):

| RS1 RS0 | CR bit 2 | Register         |
|---------|----------|------------------|
| 0    0  | 0        | DDR A            |
| 0    0  | 1        | Port / Data Reg A |
| 0    1  | —        | Control Reg A    |
| 1    0  | 0        | DDR B            |
| 1    0  | 1        | Port / Data Reg B |
| 1    1  | —        | Control Reg B    |

## Design

Rather than using callbacks, every operation that produces observable side-effects
returns an [`Outputs`] value. The caller inspects whichever `Option` fields are
`Some` and propagates those changes to the rest of the emulated system. This
approach is:

- **Allocation-free** — no heap use after construction
- **Borrow-friendly** — no self-referential closures or `Rc<RefCell<…>>`
- **Explicit** — the emulator loop only does work when outputs actually change

Strobe pulses that go low and immediately return high within a single operation
(strobe-E-reset mode) are represented by the `ca2_pulsed` / `cb2_pulsed` flags in
`Outputs` so the transient edge is not lost.

## Usage

Add to `Cargo.toml`:

```toml
[dependencies]
mc6821-pia = { path = "…" }
```

### Basic setup

```rust
use mc6821_pia::Pia6821;

let mut pia = Pia6821::new();
let init = pia.reset();

// init.port_a == Some(0xFF)  — port A pull-ups asserted
// init.ca2    == Some(true)  — CA2 released high
// init.port_b == Some((0x00, 0x00)) — port B high-impedance
```

### Configuring a port

The 6800/6802 idiom for configuring a port (replicated in Rust):

```rust
// Select DDR (control bit 2 = 0)
pia.write(0x01, 0x00);
// Set direction: upper nibble = outputs, lower nibble = inputs
pia.write(0x00, 0xF0);
// Select the port data register (control bit 2 = 1)
pia.write(0x01, 0x04);
// Write initial output values
let out = pia.write(0x00, 0xA0);
assert_eq!(out.port_a, Some(0xA0));
```

### Reacting to outputs

```rust
let out = pia.write(addr, data);

if let Some(irq) = out.irq_a {
    cpu.set_irq(irq);        // true = asserted, false = deasserted
}
if let Some(val) = out.port_a {
    peripheral_a.recv(val);
}
if let Some(state) = out.ca2 {
    if out.ca2_pulsed {
        peripheral_a.strobe(); // CA2 pulsed low then returned high
    } else {
        peripheral_a.set_ca2(state);
    }
}
```

### Driving external pins

```rust
// Peripheral drives port A input pins
pia.porta_w(0x0F);

// Peripheral drives a single line
pia.write_porta_line(3, true);

// CA1 / CA2 control lines
let out = pia.ca1_w(false);  // H→L transition — may trigger IRQ-A
let out = pia.ca2_w(true);   // only has effect when CA2 is in input mode
```

### Reading port values from an emulator

```rust
// CPU reads a register (addr = RS1:RS0)
let (value, out) = pia.read(0x00);
// Reading a port register clears IRQ flags; out may contain irq_a/irq_b changes.

// Inspect what the PIA is currently driving on its pins
let pa = pia.a_output();
let pb = pia.b_output();
let ca2 = pia.ca2_output();
```

## API reference

### `Pia6821`

| Method | Description |
|---|---|
| `new() → Self` | Create a new instance (call `reset` before use) |
| `reset() → Outputs` | Reset to power-on state; returns initial output values |
| **CPU bus** | |
| `read(addr: u8) → (u8, Outputs)` | Read register; may clear IRQ flags / strobe Cx2 |
| `write(addr: u8, data: u8) → Outputs` | Write register |
| **External pins** | |
| `porta_w(data: u8)` | Latch all Port A input pins |
| `write_porta_line(line: u8, state: bool)` | Drive a single Port A input (0–7) |
| `ca1_w(state: bool) → Outputs` | Drive CA1; may assert IRQ-A and release CA2 strobe |
| `ca2_w(state: bool) → Outputs` | Drive CA2 (input mode only) |
| `portb_w(data: u8)` | Latch all Port B input pins |
| `write_portb_line(line: u8, state: bool)` | Drive a single Port B input |
| `cb1_w(state: bool) → Outputs` | Drive CB1; may assert IRQ-B |
| `cb2_w(state: bool) → Outputs` | Drive CB2 (input mode only) |
| **Output readback** | |
| `a_output() → u8` | Current Port A output value |
| `b_output() → u8` | Current Port B output value |
| `ca2_output() → bool` | CA2 output latch |
| `ca2_output_z() → bool` | CA2 accounting for pull-up when in input mode |
| `cb2_output() → bool` | CB2 output latch |
| `cb2_output_z() → bool` | `true` when CB2 is high-impedance (input mode) |
| `irq_a_state() → bool` | Current IRQ-A line state |
| `irq_b_state() → bool` | Current IRQ-B line state |
| `port_b_z_mask() → u8` | Bitmask of Port B high-impedance (input) pins |
| `set_a_input_overrides_output_mask(mask: u8)` | Allow external devices to override Port A output pins |

### `Outputs`

| Field | Type | Meaning |
|---|---|---|
| `irq_a` | `Option<bool>` | IRQ-A line state changed |
| `irq_b` | `Option<bool>` | IRQ-B line state changed |
| `port_a` | `Option<u8>` | Port A output value changed |
| `ca2` | `Option<bool>` | CA2 output changed |
| `ca2_pulsed` | `bool` | CA2 produced a brief low pulse (strobe-E mode) |
| `port_b` | `Option<(u8, u8)>` | Port B output changed: `(data, ddr_mask)` |
| `cb2` | `Option<bool>` | CB2 output changed |
| `cb2_pulsed` | `bool` | CB2 produced a brief low pulse (strobe-E mode) |

`Outputs::any()` returns `true` if any field needs action.

## Port differences

| | Port A | Port B |
|---|---|---|
| Undriven input | `0xFF` (internal pull-ups) | `0x00` (high-impedance / undefined) |
| Reading output pins | Returns external value if driven hard enough | Returns output latch directly |
| Output override | Supported via `set_a_input_overrides_output_mask` | Not applicable |

## License

BSD-3-Clause — see [`LICENSE`](LICENSE).
