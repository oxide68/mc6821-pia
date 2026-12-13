//   Copyright 2026 Martin Åkesson
//
//   Licensed under the Apache License, Version 2.0 (the "License");
//   you may not use this file except in compliance with the License.
//   You may obtain a copy of the License at
//
//       http://www.apache.org/licenses/LICENSE-2.0
//
//   Unless required by applicable law or agreed to in writing, software
//   distributed under the License is distributed on an "AS IS" BASIS,
//   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//   See the License for the specific language governing permissions and
//   limitations under the License.

#![no_std]

//! # mc6821-pia
//!
//! A `no_std`, CPU-agnostic Motorola MC6821 / MC6820 Peripheral Interface Adapter
//! (PIA) emulator.
//!
//! Each PIA exposes two independent 8-bit bidirectional ports (A and B), each with:
//! - a **Data Direction Register** (`DDRA` / `DDRB`),
//! - a **Peripheral / Output Register** (`PRA`/`ORA` and `PRB`/`ORB`),
//! - a **Control Register** (`CRA` / `CRB`), and
//! - two interrupt/handshake control lines (`CA1`/`CA2` and `CB1`/`CB2`).
//!
//! ## Timing Model
//!
//! This crate implements an **instruction-level** timing model rather than a
//! sub-cycle E-clock phase model:
//! - Register reads, writes, and `Cx1`/`Cx2` transitions take effect immediately
//!   during the corresponding method call.
//! - E-strobe mode (`CRA`/`CRB` bits 5:3 = `101`) is represented as an atomic
//!   [`ControlOutput::PulseLow`] event rather than a multi-phase E-clock low
//!   interval.
//! - In `CB2` handshake mode (`CRB` bits 5:3 = `100`), `CB2` is restored high on
//!   the active `CB1` edge and a subsequent `ORB` write strobe is suppressed while
//!   `IRQB1` (`CRB.7`) remains set, following the MC6821 datasheet description
//!   (unverified against a physical silicon trace).
//!
//! ## Port A vs. Port B Electrical Semantics
//!
//! - **Port A** has internal pull-ups on input pins and samples the **physical pin
//!   level** on CPU reads—even for pins configured as outputs. External circuitry
//!   pulling a high Port A output pin low (e.g., open-collector or switch-matrix
//!   loading) can be modeled with [`Pia6821::set_port_a_external_low`].
//! - **Port B** has three-state (high-impedance) inputs and reads its internal
//!   output latch (`ORB`) directly for output pins, unaffected by external loads.
//!
//! ## Design
//!
//! Operations that can change external pins return an [`Outputs`] snapshot where
//! each `Option` field is `Some` **only** when that output actually changed (or
//! produced an E-cycle strobe pulse). All pin and interrupt states can also be
//! sampled directly at any time via `const fn` getters, making the chip easy to
//! integrate with both event-driven peripherals and level-sampled bus architectures
//! such as `mc6809-core` / `mc68xx-bus`.
//!
//! ## Example
//!
//! ```rust
//! use mc6821_pia::{ControlOutput, Pia6821, PortOutput};
//!
//! let mut pia = Pia6821::new();
//!
//! // Select DDRA (CRA bit 2 = 0) and configure upper nibble as outputs.
//! let _ = pia.write(1, 0x00);
//! let out = pia.write(0, 0xF0);
//! assert_eq!(out.port_a, Some(PortOutput { value: 0x0F, ddr: 0xF0 }));
//!
//! // Select PRA/ORA (CRA bit 2 = 1) and drive upper nibble to 0xA.
//! let _ = pia.write(1, 0x04);
//! let out = pia.write(0, 0xA0);
//! assert_eq!(out.port_a, Some(PortOutput { value: 0xAF, ddr: 0xF0 }));
//!
//! // Drive external input on lower nibble and read PRA.
//! pia.set_port_a_input(0x05);
//! let (val, _) = pia.read(0);
//! assert_eq!(val, 0xA5);
//! assert_eq!(pia.peek(0), 0xA5);
//! ```

#[cfg(feature = "mc68xx-bus")]
mod bus;

#[cfg(feature = "mc68xx-bus")]
pub use bus::PiaDevice;

// ---- Control register bit definitions (MC6821 datasheet) ------------------

const IRQ1_FLAG: u8 = 0x80;
const IRQ2_FLAG: u8 = 0x40;
const CTL_WRITE_MASK: u8 = 0x3F;

const IRQ1_ENABLE: u8 = 0x01;
const C1_RISING_EDGE: u8 = 0x02;
const DATA_REG_SELECT: u8 = 0x04;
const IRQ2_ENABLE: u8 = 0x08;
const C2_RISING_EDGE: u8 = 0x10;
const C2_OUTPUT_MODE: u8 = 0x20;

const C2_MODE_MASK: u8 = 0x38;
const C2_HANDSHAKE: u8 = 0x20; // bits 5:3 = 100
const C2_E_STROBE: u8 = 0x28; // bits 5:3 = 101
const C2_MANUAL_LOW: u8 = 0x30; // bits 5:3 = 110
const C2_MANUAL_HIGH: u8 = 0x38; // bits 5:3 = 111

// ---- Public output types --------------------------------------------------

/// Output state of an 8-bit PIA port.
///
/// For Port A, bits configured as inputs (`ddr` bit = 0) are weakly pulled high
/// (`1`) by internal pull-ups. For Port B, input bits are high-impedance and
/// represented as `0` in `value`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortOutput {
    /// Pin levels driven (or pulled up, for Port A) by the PIA.
    pub value: u8,
    /// Data direction mask (`1` = actively driven output, `0` = input).
    pub ddr: u8,
}

/// Observable change on a `CA2` or `CB2` control pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlOutput {
    /// Pin is actively driven low.
    Low,
    /// Pin is actively driven high.
    High,
    /// Pin pulsed low for one E cycle and returned high (E-strobe mode).
    PulseLow,
    /// Pin was released to input mode (Port A: internal pull-up; Port B: high-impedance).
    Released,
}

/// Side-effect summary returned by PIA operations.
///
/// Every `Option` field is `Some` **only** when that output changed (or pulsed)
/// during the operation.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub struct Outputs {
    /// New `IRQA` line state (`true` = asserted).
    pub irq_a: Option<bool>,
    /// New `IRQB` line state (`true` = asserted).
    pub irq_b: Option<bool>,
    /// New Port A output state.
    pub port_a: Option<PortOutput>,
    /// New Port B output state.
    pub port_b: Option<PortOutput>,
    /// New `CA2` pin state or E-strobe pulse.
    pub ca2: Option<ControlOutput>,
    /// New `CB2` pin state or E-strobe pulse.
    pub cb2: Option<ControlOutput>,
}

impl Outputs {
    /// Returns `true` if any output changed or pulsed.
    #[inline]
    pub const fn any(&self) -> bool {
        self.irq_a.is_some()
            || self.irq_b.is_some()
            || self.port_a.is_some()
            || self.port_b.is_some()
            || self.ca2.is_some()
            || self.cb2.is_some()
    }
}

// ---- Internal per-port state ----------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Port {
    /// Output data latch (`ORA` / `ORB`).
    out_latch: u8,
    /// Data direction register (`DDRA` / `DDRB`); `1` = output, `0` = input.
    ddr: u8,
    /// Control register writable bits (`CRA` / `CRB` bits 5:0).
    ctl: u8,
    /// External data pin levels.
    in_data: u8,
    /// External `Cx1` pin level.
    in_c1: bool,
    /// External `Cx2` pin level.
    in_c2: bool,
    /// Internal `Cx2` output latch (meaningful when `ctl & C2_OUTPUT_MODE != 0`).
    out_c2: bool,
    /// `IRQx1` flag (bit 7 of control register).
    irq1: bool,
    /// `IRQx2` flag (bit 6 of control register; always false when `Cx2` is output).
    irq2: bool,
}

impl Port {
    const fn new(default_in_data: u8) -> Self {
        Self {
            out_latch: 0,
            ddr: 0,
            ctl: 0,
            in_data: default_in_data,
            in_c1: true,
            in_c2: true,
            out_c2: false,
            irq1: false,
            irq2: false,
        }
    }

    fn reset(&mut self) {
        self.out_latch = 0;
        self.ddr = 0;
        self.ctl = 0;
        self.out_c2 = false;
        self.irq1 = false;
        self.irq2 = false;
    }

    #[inline]
    const fn data_selected(&self) -> bool {
        self.ctl & DATA_REG_SELECT != 0
    }

    #[inline]
    const fn c2_is_output(&self) -> bool {
        self.ctl & C2_OUTPUT_MODE != 0
    }

    #[inline]
    const fn c2_mode(&self) -> u8 {
        self.ctl & C2_MODE_MASK
    }

    #[inline]
    const fn irq_active(&self) -> bool {
        let a = self.irq1 && (self.ctl & IRQ1_ENABLE != 0);
        let b = self.irq2 && (self.ctl & IRQ2_ENABLE != 0) && !self.c2_is_output();
        a || b
    }

    #[inline]
    const fn ctl_read(&self) -> u8 {
        let mut val = self.ctl & CTL_WRITE_MASK;
        if self.irq1 {
            val |= IRQ1_FLAG;
        }
        if self.irq2 && !self.c2_is_output() {
            val |= IRQ2_FLAG;
        }
        val
    }

    #[inline]
    const fn data_read_value(&self) -> u8 {
        (self.out_latch & self.ddr) | (self.in_data & !self.ddr)
    }

    #[inline]
    const fn c2_output(&self) -> Option<bool> {
        if self.c2_is_output() {
            Some(self.out_c2)
        } else {
            None
        }
    }

    fn set_c1(&mut self, high: bool) {
        let active_edge = (self.ctl & C1_RISING_EDGE) != 0;
        if self.in_c1 != high && high == active_edge {
            self.irq1 = true;
            if self.c2_mode() == C2_HANDSHAKE && !self.out_c2 {
                self.out_c2 = true;
            }
        }
        self.in_c1 = high;
    }

    fn set_c2(&mut self, high: bool) {
        let active_edge = (self.ctl & C2_RISING_EDGE) != 0;
        if !self.c2_is_output() && self.in_c2 != high && high == active_edge {
            self.irq2 = true;
        }
        self.in_c2 = high;
    }

    fn write_ctl(&mut self, value: u8) {
        let new_ctl = value & CTL_WRITE_MASK;
        let old_mode = self.c2_mode();
        let new_mode = new_ctl & C2_MODE_MASK;
        self.ctl = new_ctl;

        if self.c2_is_output() {
            // Datasheet: IRQx2 is held at 0 whenever Cx2 is configured as an output.
            self.irq2 = false;
            match new_mode {
                C2_MANUAL_LOW => self.out_c2 = false,
                C2_MANUAL_HIGH => self.out_c2 = true,
                C2_HANDSHAKE | C2_E_STROBE => {
                    // Only initialize idle-high when entering a strobe mode;
                    // preserve an active low handshake strobe if bits 5:3 are unchanged.
                    if old_mode != new_mode {
                        self.out_c2 = true;
                    }
                }
                _ => unreachable!(),
            }
        } else {
            self.out_c2 = false;
        }
    }
}

#[derive(Clone, Copy)]
struct Snapshot {
    irq_a: bool,
    irq_b: bool,
    port_a: PortOutput,
    port_b: PortOutput,
    ca2: Option<bool>,
    cb2: Option<bool>,
}

// ---- Public Pia6821 -------------------------------------------------------

/// Motorola MC6821 / MC6820 Peripheral Interface Adapter (PIA).
///
/// Register addressing follows `RS1:RS0` (`reg & 0x03`):
/// - `0`: `DDRA` (when `CRA.2 = 0`) or `PRA`/`ORA` (when `CRA.2 = 1`)
/// - `1`: `CRA`
/// - `2`: `DDRB` (when `CRB.2 = 0`) or `PRB`/`ORB` (when `CRB.2 = 1`)
/// - `3`: `CRB`
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Pia6821 {
    port_a: Port,
    port_b: Port,
    /// Bitmask of Port A pins pulled low by external circuitry (open-collector /
    /// heavy load). Because Port A samples physical pin voltage even in output
    /// mode, bits set here read back as `0` on `PRA` reads/peeks.
    port_a_external_low: u8,
}

impl Pia6821 {
    /// Creates a new PIA in its hardware power-on / reset state.
    ///
    /// All internal registers are zeroed (all pins configured as inputs, IRQs
    /// disabled and deasserted). External pin defaults:
    /// - Port A inputs float high (`0xFF`, internal pull-ups).
    /// - Port B inputs default low (`0x00`, high-impedance).
    /// - `CA1`, `CA2`, `CB1`, `CB2` external inputs default high (`true`).
    pub const fn new() -> Self {
        Self {
            port_a: Port::new(0xFF),
            port_b: Port::new(0x00),
            port_a_external_low: 0x00,
        }
    }

    /// Asserts hardware `RESET`, clearing all internal registers and IRQ flags.
    ///
    /// External input pin states are preserved. Returns any resulting pin changes.
    pub fn reset(&mut self) -> Outputs {
        let before = self.snapshot();
        self.port_a.reset();
        self.port_b.reset();
        self.diff(before, false, false)
    }

    // ---- CPU bus interface ------------------------------------------------

    /// Reads a PIA register (`RS1:RS0 = reg & 0x03`), applying hardware side effects.
    ///
    /// Reading `PRA` or `PRB` clears both IRQ flags for that port. Reading `PRA`
    /// also triggers a `CA2` read strobe when `CA2` is configured in handshake or
    /// E-strobe mode.
    pub fn read(&mut self, reg: u8) -> (u8, Outputs) {
        let before = self.snapshot();
        let mut ca2_pulsed = false;

        let value = match reg & 0x03 {
            0 => {
                if self.port_a.data_selected() {
                    let val = self.port_a_read_value();
                    self.port_a.irq1 = false;
                    self.port_a.irq2 = false;
                    match self.port_a.c2_mode() {
                        C2_HANDSHAKE => self.port_a.out_c2 = false,
                        C2_E_STROBE => {
                            self.port_a.out_c2 = true;
                            ca2_pulsed = true;
                        }
                        _ => {}
                    }
                    val
                } else {
                    self.port_a.ddr
                }
            }
            1 => self.port_a.ctl_read(),
            2 => {
                if self.port_b.data_selected() {
                    let val = self.port_b.data_read_value();
                    self.port_b.irq1 = false;
                    self.port_b.irq2 = false;
                    val
                } else {
                    self.port_b.ddr
                }
            }
            3 => self.port_b.ctl_read(),
            _ => unreachable!(),
        };

        (value, self.diff(before, ca2_pulsed, false))
    }

    /// Inspects a PIA register (`RS1:RS0 = reg & 0x03`) without side effects.
    ///
    /// Suitable for debuggers and `BusDevice::peek`. Does not clear IRQ flags or
    /// trigger `CA2` strobes.
    pub const fn peek(&self, reg: u8) -> u8 {
        match reg & 0x03 {
            0 => {
                if self.port_a.data_selected() {
                    self.port_a_read_value()
                } else {
                    self.port_a.ddr
                }
            }
            1 => self.port_a.ctl_read(),
            2 => {
                if self.port_b.data_selected() {
                    self.port_b.data_read_value()
                } else {
                    self.port_b.ddr
                }
            }
            3 => self.port_b.ctl_read(),
            _ => unreachable!(),
        }
    }

    /// Writes a PIA register (`RS1:RS0 = reg & 0x03`).
    ///
    /// Writing `ORB` triggers a `CB2` write strobe when `CB2` is configured in
    /// handshake mode (when `IRQB1` is clear) or E-strobe mode.
    pub fn write(&mut self, reg: u8, value: u8) -> Outputs {
        let before = self.snapshot();
        let mut cb2_pulsed = false;

        match reg & 0x03 {
            0 => {
                if self.port_a.data_selected() {
                    self.port_a.out_latch = value;
                } else {
                    self.port_a.ddr = value;
                }
            }
            1 => self.port_a.write_ctl(value),
            2 => {
                if self.port_b.data_selected() {
                    self.port_b.out_latch = value;
                    match self.port_b.c2_mode() {
                        C2_HANDSHAKE => {
                            if !self.port_b.irq1 {
                                self.port_b.out_c2 = false;
                            }
                        }
                        C2_E_STROBE => {
                            self.port_b.out_c2 = true;
                            cb2_pulsed = true;
                        }
                        _ => {}
                    }
                } else {
                    self.port_b.ddr = value;
                }
            }
            3 => self.port_b.write_ctl(value),
            _ => unreachable!(),
        }

        self.diff(before, false, cb2_pulsed)
    }

    // ---- External pin inputs ----------------------------------------------

    /// Drives all 8 external input pins on Port A (`PA0`–`PA7`).
    #[inline]
    pub fn set_port_a_input(&mut self, value: u8) {
        self.port_a.in_data = value;
    }

    /// Sets the bitmask of Port A pins pulled low by external circuitry.
    ///
    /// Unlike Port B (which reads its internal `ORB` latch for output pins),
    /// Port A samples the physical pin level on CPU reads even for pins
    /// configured as outputs. Setting a bit in `low_mask` models an external
    /// open-collector driver or heavy load pulling that pin low, so `PRA` reads
    /// and peeks return `0` on that bit even when `ORA` drives `1`.
    ///
    /// Defaults to `0x00` (unloaded) and is preserved across hardware `RESET`.
    #[inline]
    pub fn set_port_a_external_low(&mut self, low_mask: u8) {
        self.port_a_external_low = low_mask;
    }

    /// Drives a single external input pin on Port A (`0..=7`).
    ///
    /// # Panics
    ///
    /// Panics if `pin >= 8`.
    #[inline]
    pub fn set_port_a_pin(&mut self, pin: u8, high: bool) {
        assert!(pin < 8, "Port A pin index out of range: {pin}");
        let mask = 1u8 << pin;
        if high {
            self.port_a.in_data |= mask;
        } else {
            self.port_a.in_data &= !mask;
        }
    }

    /// Drives all 8 external input pins on Port B (`PB0`–`PB7`).
    #[inline]
    pub fn set_port_b_input(&mut self, value: u8) {
        self.port_b.in_data = value;
    }

    /// Drives a single external input pin on Port B (`0..=7`).
    ///
    /// # Panics
    ///
    /// Panics if `pin >= 8`.
    #[inline]
    pub fn set_port_b_pin(&mut self, pin: u8, high: bool) {
        assert!(pin < 8, "Port B pin index out of range: {pin}");
        let mask = 1u8 << pin;
        if high {
            self.port_b.in_data |= mask;
        } else {
            self.port_b.in_data &= !mask;
        }
    }

    /// Drives the external `CA1` interrupt/handshake input pin.
    pub fn set_ca1(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.port_a.set_c1(high);
        self.diff(before, false, false)
    }

    /// Drives the external `CA2` input pin (only triggers `IRQA2` when `CA2` is an input).
    pub fn set_ca2(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.port_a.set_c2(high);
        self.diff(before, false, false)
    }

    /// Drives the external `CB1` interrupt/handshake input pin.
    pub fn set_cb1(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.port_b.set_c1(high);
        self.diff(before, false, false)
    }

    /// Drives the external `CB2` input pin (only triggers `IRQB2` when `CB2` is an input).
    pub fn set_cb2(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.port_b.set_c2(high);
        self.diff(before, false, false)
    }

    // ---- Pin and register inspection --------------------------------------

    /// Returns `true` when `IRQA` is asserted.
    #[inline]
    pub const fn irq_a(&self) -> bool {
        self.port_a.irq_active()
    }

    /// Returns `true` when `IRQB` is asserted.
    #[inline]
    pub const fn irq_b(&self) -> bool {
        self.port_b.irq_active()
    }

    /// Returns the levels currently driven (or pulled up) by the PIA on Port A.
    #[inline]
    pub const fn port_a_output(&self) -> PortOutput {
        PortOutput {
            value: (self.port_a.out_latch & self.port_a.ddr) | !self.port_a.ddr,
            ddr: self.port_a.ddr,
        }
    }

    /// Returns the levels currently driven by the PIA on Port B.
    /// Input bits (`ddr` bit = 0) are high-impedance and represented as `0`.
    #[inline]
    pub const fn port_b_output(&self) -> PortOutput {
        PortOutput {
            value: self.port_b.out_latch & self.port_b.ddr,
            ddr: self.port_b.ddr,
        }
    }

    /// Returns the raw Port A output latch (`ORA`).
    #[inline]
    pub const fn port_a_latch(&self) -> u8 {
        self.port_a.out_latch
    }

    /// Returns the raw Port B output latch (`ORB`).
    #[inline]
    pub const fn port_b_latch(&self) -> u8 {
        self.port_b.out_latch
    }

    /// Returns `DDRA` (`1` = output, `0` = input).
    #[inline]
    pub const fn ddr_a(&self) -> u8 {
        self.port_a.ddr
    }

    /// Returns `DDRB` (`1` = output, `0` = input).
    #[inline]
    pub const fn ddr_b(&self) -> u8 {
        self.port_b.ddr
    }

    /// Returns `CRA` including its read-only IRQ flags (bits 7:6).
    #[inline]
    pub const fn cra(&self) -> u8 {
        self.port_a.ctl_read()
    }

    /// Returns `CRB` including its read-only IRQ flags (bits 7:6).
    #[inline]
    pub const fn crb(&self) -> u8 {
        self.port_b.ctl_read()
    }

    /// Returns `Some(level)` when `CA2` is configured as an output, or `None`
    /// when `CA2` is an input (pulled high internally).
    #[inline]
    pub const fn ca2_output(&self) -> Option<bool> {
        self.port_a.c2_output()
    }

    /// Returns `Some(level)` when `CB2` is configured as an output, or `None`
    /// when `CB2` is an input (high-impedance).
    #[inline]
    pub const fn cb2_output(&self) -> Option<bool> {
        self.port_b.c2_output()
    }

    // ---- Internal snapshot/diff helpers -----------------------------------

    #[inline]
    const fn port_a_read_value(&self) -> u8 {
        self.port_a.data_read_value() & !self.port_a_external_low
    }

    #[inline]
    const fn snapshot(&self) -> Snapshot {
        Snapshot {
            irq_a: self.irq_a(),
            irq_b: self.irq_b(),
            port_a: self.port_a_output(),
            port_b: self.port_b_output(),
            ca2: self.ca2_output(),
            cb2: self.cb2_output(),
        }
    }

    fn diff(&self, before: Snapshot, ca2_pulsed: bool, cb2_pulsed: bool) -> Outputs {
        let after = self.snapshot();
        Outputs {
            irq_a: (after.irq_a != before.irq_a).then_some(after.irq_a),
            irq_b: (after.irq_b != before.irq_b).then_some(after.irq_b),
            port_a: (after.port_a != before.port_a).then_some(after.port_a),
            port_b: (after.port_b != before.port_b).then_some(after.port_b),
            ca2: diff_c2(before.ca2, after.ca2, ca2_pulsed),
            cb2: diff_c2(before.cb2, after.cb2, cb2_pulsed),
        }
    }
}

#[inline]
const fn diff_c2(before: Option<bool>, after: Option<bool>, pulsed: bool) -> Option<ControlOutput> {
    if pulsed {
        return Some(ControlOutput::PulseLow);
    }
    match (before, after) {
        (Some(a), Some(b)) if a == b => None,
        (None, None) => None,
        (_, Some(true)) => Some(ControlOutput::High),
        (_, Some(false)) => Some(ControlOutput::Low),
        (_, None) => Some(ControlOutput::Released),
    }
}

impl Default for Pia6821 {
    fn default() -> Self {
        Self::new()
    }
}

// ---- Unit tests -----------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_on_and_noop_reset() {
        let mut pia = Pia6821::new();
        assert!(!pia.irq_a());
        assert!(!pia.irq_b());
        assert_eq!(pia.port_a_output(), PortOutput { value: 0xFF, ddr: 0x00 });
        assert_eq!(pia.port_b_output(), PortOutput { value: 0x00, ddr: 0x00 });
        assert_eq!(pia.ca2_output(), None);
        assert_eq!(pia.cb2_output(), None);
        assert_eq!(pia.cra(), 0x00);
        assert_eq!(pia.crb(), 0x00);

        let out = pia.reset();
        assert!(!out.any());
    }

    #[test]
    fn reset_restores_registers_and_reports_exact_delta() {
        let mut pia = Pia6821::new();
        // Drive Port A low on all pins, assert IRQA, drive CA2 and CB2 low.
        let _ = pia.write(0, 0xFF); // DDRA = all outputs
        let _ = pia.write(1, 0x35); // CRA: CA2 manual low, PRA selected, IRQ1 enabled
        let _ = pia.write(2, 0xFF); // DDRB = all outputs
        let _ = pia.write(3, 0x35); // CRB: CB2 manual low, PRB selected, IRQ1 enabled
        let _ = pia.write(2, 0xAA); // ORB = 0xAA
        let _ = pia.set_ca1(false); // assert IRQA
        let _ = pia.set_cb1(false); // assert IRQB
        pia.set_port_a_input(0x00); // external device holds Port A low

        assert!(pia.irq_a());
        assert!(pia.irq_b());

        let out = pia.reset();
        assert_eq!(out.irq_a, Some(false));
        assert_eq!(out.irq_b, Some(false));
        assert_eq!(out.port_a, Some(PortOutput { value: 0xFF, ddr: 0x00 }));
        assert_eq!(out.port_b, Some(PortOutput { value: 0x00, ddr: 0x00 }));
        assert_eq!(out.ca2, Some(ControlOutput::Released));
        assert_eq!(out.cb2, Some(ControlOutput::Released));
        assert_eq!(out.port_a.unwrap(), pia.port_a_output());
        assert_eq!(pia.port_a_latch(), 0);
        assert_eq!(pia.port_b_latch(), 0);
        assert_eq!(pia.ddr_a(), 0);
        assert_eq!(pia.ddr_b(), 0);
        assert_eq!(pia.cra(), 0);
        assert_eq!(pia.crb(), 0);

        // External Port A input is preserved across reset.
        let _ = pia.write(1, 0x04);
        assert_eq!(pia.peek(0), 0x00);
    }

    #[test]
    fn ddr_and_data_register_selection_and_peek() {
        let mut pia = Pia6821::new();

        // CRA bit 2 = 0 selects DDRA.
        let out = pia.write(0, 0xF0);
        assert_eq!(out.port_a, Some(PortOutput { value: 0x0F, ddr: 0xF0 }));
        assert_eq!(pia.peek(0), 0xF0);
        assert_eq!(pia.read(0), (0xF0, Outputs::default()));

        // Writing the same DDRA emits no change.
        assert!(!pia.write(0, 0xF0).any());

        // Select PRA/ORA.
        let _ = pia.write(1, 0x04);
        let out = pia.write(0, 0xA0);
        assert_eq!(out.port_a, Some(PortOutput { value: 0xAF, ddr: 0xF0 }));
        assert_eq!(pia.peek(0), 0xAF);

        // Writing unchanged ORA emits no change.
        assert!(!pia.write(0, 0xA0).any());

        // External input on lower nibble affects read/peek, NOT port_a_output.
        pia.set_port_a_input(0x05);
        assert_eq!(pia.peek(0), 0xA5);
        assert_eq!(pia.read(0), (0xA5, Outputs::default()));
        assert_eq!(pia.port_a_output(), PortOutput { value: 0xAF, ddr: 0xF0 });
    }

    #[test]
    fn port_write_while_all_inputs_latches_without_emitting_output() {
        let mut pia = Pia6821::new();
        let _ = pia.write(1, 0x04); // select ORA while DDRA = 0x00
        assert!(!pia.write(0, 0x5A).any());
        assert_eq!(pia.port_a_latch(), 0x5A);

        // Switching DDRA to outputs now drives the latched 0x5A.
        let _ = pia.write(1, 0x00);
        let out = pia.write(0, 0xFF);
        assert_eq!(out.port_a, Some(PortOutput { value: 0x5A, ddr: 0xFF }));
    }

    #[test]
    fn port_b_mixed_direction_and_hi_z() {
        let mut pia = Pia6821::new();
        let out = pia.write(2, 0xF0); // DDRB = upper nibble outputs
        assert_eq!(out.port_b, Some(PortOutput { value: 0x00, ddr: 0xF0 }));

        let _ = pia.write(3, 0x04); // select ORB/PRB
        let out = pia.write(2, 0xC3); // lower bits ignored on output pins
        assert_eq!(out.port_b, Some(PortOutput { value: 0xC0, ddr: 0xF0 }));
        assert_eq!(pia.port_b_latch(), 0xC3);

        pia.set_port_b_input(0x05);
        assert_eq!(pia.peek(2), 0xC5);
        assert_eq!(pia.read(2), (0xC5, Outputs::default()));
    }

    #[test]
    fn single_pin_setters() {
        let mut pia = Pia6821::new();
        let _ = pia.write(1, 0x04);
        let _ = pia.write(3, 0x04);

        pia.set_port_a_pin(3, false);
        assert_eq!(pia.peek(0), 0xF7);
        pia.set_port_a_pin(3, true);
        assert_eq!(pia.peek(0), 0xFF);

        pia.set_port_b_pin(6, true);
        assert_eq!(pia.peek(2), 0x40);
        pia.set_port_b_pin(6, false);
        assert_eq!(pia.peek(2), 0x00);
    }

    #[test]
    #[should_panic(expected = "Port A pin index out of range")]
    fn port_a_pin_out_of_range_panics() {
        let mut pia = Pia6821::new();
        pia.set_port_a_pin(8, true);
    }

    #[test]
    #[should_panic(expected = "Port B pin index out of range")]
    fn port_b_pin_out_of_range_panics() {
        let mut pia = Pia6821::new();
        pia.set_port_b_pin(8, true);
    }

    #[test]
    fn ca1_and_cb1_interrupt_edges_and_masking() {
        let mut pia = Pia6821::new();
        // CRA: PRA selected, CA1 falling edge, IRQ1 disabled.
        let _ = pia.write(1, 0x04);

        // Active falling edge sets flag but does not assert IRQA while masked.
        let out = pia.set_ca1(false);
        assert!(!out.any());
        assert_eq!(pia.cra() & IRQ1_FLAG, IRQ1_FLAG);
        assert!(!pia.irq_a());

        // Enabling IRQ1 while flag is already set immediately asserts IRQA.
        let out = pia.write(1, 0x05);
        assert_eq!(out.irq_a, Some(true));
        assert!(pia.irq_a());

        // Disabling IRQ1 deasserts IRQA while leaving flag set.
        let out = pia.write(1, 0x04);
        assert_eq!(out.irq_a, Some(false));
        assert_eq!(pia.cra() & IRQ1_FLAG, IRQ1_FLAG);

        // Re-enable, verify peek does NOT clear IRQ, then read PRA to clear.
        let _ = pia.write(1, 0x05);
        let _ = pia.peek(0);
        assert!(pia.irq_a());
        let (_, out) = pia.read(0);
        assert_eq!(out.irq_a, Some(false));
        assert_eq!(pia.cra() & IRQ1_FLAG, 0);

        // Rising edge on CB1.
        let _ = pia.write(3, 0x07); // PRB selected, CB1 rising edge, IRQ1 enabled
        assert!(!pia.set_cb1(false).any());
        let out = pia.set_cb1(true);
        assert_eq!(out.irq_b, Some(true));
        assert_eq!(pia.crb() & IRQ1_FLAG, IRQ1_FLAG);
        let (_, out) = pia.read(2);
        assert_eq!(out.irq_b, Some(false));
        assert_eq!(pia.crb() & IRQ1_FLAG, 0);
    }

    #[test]
    fn ca2_and_cb2_input_interrupts_and_clearing_on_output_mode() {
        let mut pia = Pia6821::new();
        // CA2 input, falling edge, IRQ2 disabled; CB2 input, rising edge, IRQ2 enabled.
        let _ = pia.write(1, 0x04);
        let _ = pia.write(3, 0x1C);

        // Trigger CA2 falling edge (flag set, IRQ masked).
        assert!(!pia.set_ca2(false).any());
        assert_eq!(pia.cra() & IRQ2_FLAG, IRQ2_FLAG);

        // Switching CA2 to output mode clears IRQ2 permanently so it cannot resurrect.
        let out = pia.write(1, 0x3C); // manual high
        assert_eq!(out.irq_a, None);
        assert_eq!(out.ca2, Some(ControlOutput::High));
        assert_eq!(pia.cra() & IRQ2_FLAG, 0);
        // Switching back to input mode with IRQ2 enabled must NOT assert IRQA.
        let out = pia.write(1, 0x0C);
        assert_eq!(out.irq_a, None);
        assert_eq!(out.ca2, Some(ControlOutput::Released));
        assert_eq!(pia.cra() & IRQ2_FLAG, 0);

        // CB2 rising edge asserts IRQB.
        assert!(!pia.set_cb2(false).any());
        let out = pia.set_cb2(true);
        assert_eq!(out.irq_b, Some(true));
        assert_eq!(pia.crb() & IRQ2_FLAG, IRQ2_FLAG);
        let (_, out) = pia.read(2);
        assert_eq!(out.irq_b, Some(false));
        assert_eq!(pia.crb() & IRQ2_FLAG, 0);
    }

    #[test]
    fn ca2_and_cb2_manual_output_and_input_mode_isolation() {
        let mut pia = Pia6821::new();

        // Writing CRB in input mode must never mutate cb2_output or emit cb2 changes.
        for crb in [0x00, 0x04, 0x0C, 0x14, 0x1C] {
            let out = pia.write(3, crb);
            assert_eq!(out.cb2, None);
            assert_eq!(pia.cb2_output(), None);
        }

        // Manual low / high / released on CA2 and CB2.
        assert_eq!(pia.write(1, 0x34).ca2, Some(ControlOutput::Low));
        assert_eq!(pia.ca2_output(), Some(false));
        assert_eq!(pia.write(1, 0x3C).ca2, Some(ControlOutput::High));
        assert_eq!(pia.ca2_output(), Some(true));
        assert_eq!(pia.write(1, 0x04).ca2, Some(ControlOutput::Released));
        assert_eq!(pia.ca2_output(), None);

        assert_eq!(pia.write(3, 0x34).cb2, Some(ControlOutput::Low));
        assert_eq!(pia.cb2_output(), Some(false));
        assert_eq!(pia.write(3, 0x3C).cb2, Some(ControlOutput::High));
        assert_eq!(pia.cb2_output(), Some(true));
        assert_eq!(pia.write(3, 0x04).cb2, Some(ControlOutput::Released));
        assert_eq!(pia.cb2_output(), None);
    }

    #[test]
    fn ca2_handshake_and_e_strobe() {
        let mut pia = Pia6821::new();

        // Enter CA2 handshake mode (bits 5:3 = 100), PRA selected, IRQ1 enabled.
        let out = pia.write(1, 0x25);
        assert_eq!(out.ca2, Some(ControlOutput::High));
        assert_eq!(pia.ca2_output(), Some(true));

        // Reading PRA drives CA2 low.
        let (_, out) = pia.read(0);
        assert_eq!(out.ca2, Some(ControlOutput::Low));
        assert_eq!(pia.ca2_output(), Some(false));

        // Toggling CRA bit 2 (DDR select) while staying in handshake mode preserves low CA2.
        assert_eq!(pia.write(1, 0x21).ca2, None);
        assert_eq!(pia.ca2_output(), Some(false));
        assert_eq!(pia.write(1, 0x25).ca2, None);
        assert_eq!(pia.ca2_output(), Some(false));

        // Active CA1 edge restores CA2 high and asserts IRQA.
        let out = pia.set_ca1(false);
        assert_eq!(out.ca2, Some(ControlOutput::High));
        assert_eq!(out.irq_a, Some(true));
        assert_eq!(pia.ca2_output(), Some(true));

        // E-strobe mode (bits 5:3 = 101): PRA read emits PulseLow and stays high.
        let _ = pia.write(1, 0x2C);
        let (_, out) = pia.read(0);
        assert_eq!(out.ca2, Some(ControlOutput::PulseLow));
        assert_eq!(pia.ca2_output(), Some(true));
    }

    #[test]
    fn cb2_handshake_and_e_strobe() {
        let mut pia = Pia6821::new();
        let _ = pia.write(2, 0xFF); // DDRB = all outputs

        // Enter CB2 handshake mode (bits 5:3 = 100), PRB selected, CB1 falling, IRQ1 enabled.
        let out = pia.write(3, 0x25);
        assert_eq!(out.cb2, Some(ControlOutput::High));

        // Writing ORB drops CB2 low (since IRQB1 is clear).
        let out = pia.write(2, 0xAB);
        assert_eq!(out.port_b, Some(PortOutput { value: 0xAB, ddr: 0xFF }));
        assert_eq!(out.cb2, Some(ControlOutput::Low));

        // Toggling CRB bit 2 while staying in handshake mode preserves low CB2.
        assert_eq!(pia.write(3, 0x21).cb2, None);
        assert_eq!(pia.write(3, 0x25).cb2, None);
        assert_eq!(pia.cb2_output(), Some(false));

        // Active CB1 edge restores CB2 high and sets IRQB1.
        let out = pia.set_cb1(false);
        assert_eq!(out.cb2, Some(ControlOutput::High));
        assert_eq!(out.irq_b, Some(true));

        // While IRQB1 is still set, another ORB write does NOT drop CB2.
        let out = pia.write(2, 0xCD);
        assert_eq!(out.port_b, Some(PortOutput { value: 0xCD, ddr: 0xFF }));
        assert_eq!(out.cb2, None);
        assert_eq!(pia.cb2_output(), Some(true));

        // Reading PRB clears IRQB1 without altering CB2; next ORB write strobes again.
        let (_, out) = pia.read(2);
        assert_eq!(out.irq_b, Some(false));
        assert_eq!(out.cb2, None);
        let out = pia.write(2, 0xCD);
        assert_eq!(out.port_b, None); // data unchanged
        assert_eq!(out.cb2, Some(ControlOutput::Low)); // strobe still fired

        // E-strobe mode (bits 5:3 = 101): ORB write emits PulseLow even if data is unchanged.
        let _ = pia.write(3, 0x2C);
        let out = pia.write(2, 0xCD);
        assert_eq!(out.port_b, None);
        assert_eq!(out.cb2, Some(ControlOutput::PulseLow));
        assert_eq!(pia.cb2_output(), Some(true));
    }

    #[test]
    fn port_a_samples_physical_pin_under_external_load() {
        let mut pia = Pia6821::new();
        let _ = pia.write(0, 0xFF); // DDRA = all outputs
        let _ = pia.write(1, 0x04); // select PRA/ORA
        let _ = pia.write(0, 0xFF); // drive all Port A outputs high

        // Unloaded readback sees the driven high bits.
        assert_eq!(pia.peek(0), 0xFF);
        assert_eq!(pia.read(0).0, 0xFF);

        // External circuitry pulls lower nibble low; PRA reads physical pin levels
        // while ORA latch and PIA-driven output stay 0xFF.
        pia.set_port_a_external_low(0x0F);
        assert_eq!(pia.peek(0), 0xF0);
        assert_eq!(pia.read(0).0, 0xF0);
        assert_eq!(pia.port_a_latch(), 0xFF);
        assert_eq!(pia.port_a_output(), PortOutput { value: 0xFF, ddr: 0xFF });

        // Releasing external load restores high readback.
        pia.set_port_a_external_low(0x00);
        assert_eq!(pia.peek(0), 0xFF);
    }

    #[test]
    fn control_register_upper_bits_are_read_only() {
        let mut pia = Pia6821::new();
        let _ = pia.write(1, 0x05);
        let _ = pia.set_ca1(false);
        let _ = pia.write(1, 0xFF);
        assert_eq!(pia.cra(), 0xBF); // IRQ1 preserved, IRQ2 cleared by output mode, lower 6 bits = 0x3F
    }
}
