// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The oxide68 Contributors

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

impl PortOutput {
    /// Mask of pins actively driven high. Excludes Port A input pull-ups.
    #[inline]
    #[must_use]
    pub const fn driven_high(self) -> u8 {
        self.value & self.ddr
    }

    /// Mask of pins actively driven low. Excludes high-impedance Port B inputs.
    #[inline]
    #[must_use]
    pub const fn driven_low(self) -> u8 {
        !self.value & self.ddr
    }

    /// Mask of pins configured as outputs.
    #[inline]
    #[must_use]
    pub const fn output_mask(self) -> u8 {
        self.ddr
    }

    /// Mask of pins configured as inputs, regardless of their logic levels.
    #[inline]
    #[must_use]
    pub const fn input_mask(self) -> u8 {
        !self.ddr
    }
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
    #[must_use]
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

#[derive(Debug, Clone, PartialEq, Eq)]
struct Port {
    /// Output data latch (`ORA` / `ORB`).
    out_latch: u8,
    /// Data direction register (`DDRA` / `DDRB`); `1` = output, `0` = input.
    ddr: u8,
    /// Control register (`CRA` / `CRB`), including read-only IRQ flags in bits 7:6.
    /// Invariant: bit 6 (`IRQ2_FLAG`) is always `0` when bit 5 (`C2_OUTPUT_MODE`) is `1`.
    ctl: u8,
    /// External data pin levels.
    in_data: u8,
    /// External `Cx1` pin level.
    in_c1: bool,
    /// External `Cx2` pin level.
    in_c2: bool,
    /// Internal `Cx2` output latch (meaningful when `ctl & C2_OUTPUT_MODE != 0`).
    out_c2: bool,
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
        }
    }

    const fn reset(&mut self) {
        self.out_latch = 0;
        self.ddr = 0;
        self.ctl = 0;
        self.out_c2 = false;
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
    const fn irq1_set(&self) -> bool {
        self.ctl & IRQ1_FLAG != 0
    }

    #[inline]
    const fn clear_irqs(&mut self) {
        self.ctl &= !(IRQ1_FLAG | IRQ2_FLAG);
    }

    #[inline]
    const fn irq_active(&self) -> bool {
        let a = (self.ctl & IRQ1_FLAG != 0) && (self.ctl & IRQ1_ENABLE != 0);
        let b =
            (self.ctl & IRQ2_FLAG != 0) && (self.ctl & IRQ2_ENABLE != 0) && !self.c2_is_output();
        a || b
    }

    #[inline]
    const fn ctl_read(&self) -> u8 {
        self.ctl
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

    const fn set_c1(&mut self, high: bool) {
        let active_edge = (self.ctl & C1_RISING_EDGE) != 0;
        if self.in_c1 != high && high == active_edge {
            self.ctl |= IRQ1_FLAG;
            if self.c2_mode() == C2_HANDSHAKE && !self.out_c2 {
                self.out_c2 = true;
            }
        }
        self.in_c1 = high;
    }

    const fn set_c2(&mut self, high: bool) {
        let active_edge = (self.ctl & C2_RISING_EDGE) != 0;
        if !self.c2_is_output() && self.in_c2 != high && high == active_edge {
            self.ctl |= IRQ2_FLAG;
        }
        self.in_c2 = high;
    }

    fn write_ctl(&mut self, value: u8) {
        let new_ctl = value & CTL_WRITE_MASK;
        let old_mode = self.c2_mode();
        let new_mode = new_ctl & C2_MODE_MASK;

        if new_ctl & C2_OUTPUT_MODE != 0 {
            // Datasheet: IRQx2 is held at 0 whenever Cx2 is configured as an output.
            self.ctl = (self.ctl & IRQ1_FLAG) | new_ctl;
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
            self.ctl = (self.ctl & (IRQ1_FLAG | IRQ2_FLAG)) | new_ctl;
            self.out_c2 = false;
        }
    }
}

#[derive(Clone, Copy)]
enum StrobePulse {
    None,
    Ca2,
    Cb2,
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
    a: Port,
    b: Port,
    /// Bitmask of Port A pins pulled low by external circuitry (open-collector /
    /// heavy load). Because Port A samples physical pin voltage even in output
    /// mode, bits set here read back as `0` on `PRA` reads/peeks.
    a_external_low: u8,
}

impl Pia6821 {
    /// Creates a new PIA in its hardware power-on / reset state.
    ///
    /// All internal registers are zeroed (all pins configured as inputs, IRQs
    /// disabled and deasserted). External pin defaults:
    /// - Port A inputs float high (`0xFF`, internal pull-ups).
    /// - Port B inputs default low (`0x00`, high-impedance).
    /// - `CA1`, `CA2`, `CB1`, `CB2` external inputs default high (`true`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            a: Port::new(0xFF),
            b: Port::new(0x00),
            a_external_low: 0x00,
        }
    }

    /// Asserts hardware `RESET`, clearing all internal registers and IRQ flags.
    ///
    /// External input pin states are preserved. Returns any resulting pin changes.
    pub fn reset(&mut self) -> Outputs {
        let before = self.snapshot();
        self.a.reset();
        self.b.reset();
        self.diff(before, StrobePulse::None)
    }

    // ---- CPU bus interface ------------------------------------------------

    /// Reads a PIA register (`RS1:RS0 = reg & 0x03`), applying hardware side effects.
    ///
    /// Reading `PRA` or `PRB` clears both IRQ flags for that port. Reading `PRA`
    /// also triggers a `CA2` read strobe when `CA2` is configured in handshake or
    /// E-strobe mode.
    pub fn read(&mut self, reg: u8) -> (u8, Outputs) {
        let before = self.snapshot();
        let mut pulse = StrobePulse::None;

        let value = match reg & 0x03 {
            0 => {
                if self.a.data_selected() {
                    let val = self.port_a_read_value();
                    self.a.clear_irqs();
                    match self.a.c2_mode() {
                        C2_HANDSHAKE => self.a.out_c2 = false,
                        C2_E_STROBE => {
                            self.a.out_c2 = true;
                            pulse = StrobePulse::Ca2;
                        }
                        _ => {}
                    }
                    val
                } else {
                    self.a.ddr
                }
            }
            1 => self.a.ctl_read(),
            2 => {
                if self.b.data_selected() {
                    let val = self.b.data_read_value();
                    self.b.clear_irqs();
                    val
                } else {
                    self.b.ddr
                }
            }
            3 => self.b.ctl_read(),
            _ => unreachable!(),
        };

        (value, self.diff(before, pulse))
    }

    /// Inspects a PIA register (`RS1:RS0 = reg & 0x03`) without side effects.
    ///
    /// Suitable for debuggers and `BusDevice::peek`. Does not clear IRQ flags or
    /// trigger `CA2` strobes.
    #[must_use]
    pub const fn peek(&self, reg: u8) -> u8 {
        match reg & 0x03 {
            0 => {
                if self.a.data_selected() {
                    self.port_a_read_value()
                } else {
                    self.a.ddr
                }
            }
            1 => self.a.ctl_read(),
            2 => {
                if self.b.data_selected() {
                    self.b.data_read_value()
                } else {
                    self.b.ddr
                }
            }
            3 => self.b.ctl_read(),
            _ => unreachable!(),
        }
    }

    /// Writes a PIA register (`RS1:RS0 = reg & 0x03`).
    ///
    /// Writing `ORB` triggers a `CB2` write strobe when `CB2` is configured in
    /// handshake mode (when `IRQB1` is clear) or E-strobe mode.
    pub fn write(&mut self, reg: u8, value: u8) -> Outputs {
        let before = self.snapshot();
        let mut pulse = StrobePulse::None;

        match reg & 0x03 {
            0 => {
                if self.a.data_selected() {
                    self.a.out_latch = value;
                } else {
                    self.a.ddr = value;
                }
            }
            1 => self.a.write_ctl(value),
            2 => {
                if self.b.data_selected() {
                    self.b.out_latch = value;
                    match self.b.c2_mode() {
                        C2_HANDSHAKE => {
                            if !self.b.irq1_set() {
                                self.b.out_c2 = false;
                            }
                        }
                        C2_E_STROBE => {
                            self.b.out_c2 = true;
                            pulse = StrobePulse::Cb2;
                        }
                        _ => {}
                    }
                } else {
                    self.b.ddr = value;
                }
            }
            3 => self.b.write_ctl(value),
            _ => unreachable!(),
        }

        self.diff(before, pulse)
    }

    // ---- External pin inputs ----------------------------------------------

    /// Drives all 8 external input pins on Port A (`PA0`–`PA7`).
    #[inline]
    pub const fn set_port_a_input(&mut self, value: u8) {
        self.a.in_data = value;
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
    pub const fn set_port_a_external_low(&mut self, low_mask: u8) {
        self.a_external_low = low_mask;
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
            self.a.in_data |= mask;
        } else {
            self.a.in_data &= !mask;
        }
    }

    /// Drives all 8 external input pins on Port B (`PB0`–`PB7`).
    #[inline]
    pub const fn set_port_b_input(&mut self, value: u8) {
        self.b.in_data = value;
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
            self.b.in_data |= mask;
        } else {
            self.b.in_data &= !mask;
        }
    }

    /// Drives the external `CA1` interrupt/handshake input pin.
    pub fn set_ca1(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.a.set_c1(high);
        self.diff(before, StrobePulse::None)
    }

    /// Drives the external `CA2` input pin (only triggers `IRQA2` when `CA2` is an input).
    pub fn set_ca2(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.a.set_c2(high);
        self.diff(before, StrobePulse::None)
    }

    /// Drives the external `CB1` interrupt/handshake input pin.
    pub fn set_cb1(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.b.set_c1(high);
        self.diff(before, StrobePulse::None)
    }

    /// Drives the external `CB2` input pin (only triggers `IRQB2` when `CB2` is an input).
    pub fn set_cb2(&mut self, high: bool) -> Outputs {
        let before = self.snapshot();
        self.b.set_c2(high);
        self.diff(before, StrobePulse::None)
    }

    // ---- Pin and register inspection --------------------------------------

    /// Returns `true` when `IRQA` is asserted.
    #[inline]
    #[must_use]
    pub const fn irq_a(&self) -> bool {
        self.a.irq_active()
    }

    /// Returns `true` when `IRQB` is asserted.
    #[inline]
    #[must_use]
    pub const fn irq_b(&self) -> bool {
        self.b.irq_active()
    }

    /// Returns the levels currently driven (or pulled up) by the PIA on Port A.
    #[inline]
    #[must_use]
    pub const fn port_a_output(&self) -> PortOutput {
        PortOutput {
            value: (self.a.out_latch & self.a.ddr) | !self.a.ddr,
            ddr: self.a.ddr,
        }
    }

    /// Returns the levels currently driven by the PIA on Port B.
    /// Input bits (`ddr` bit = 0) are high-impedance and represented as `0`.
    #[inline]
    #[must_use]
    pub const fn port_b_output(&self) -> PortOutput {
        PortOutput {
            value: self.b.out_latch & self.b.ddr,
            ddr: self.b.ddr,
        }
    }

    /// Returns the raw Port A output latch (`ORA`).
    #[inline]
    #[must_use]
    pub const fn port_a_latch(&self) -> u8 {
        self.a.out_latch
    }

    /// Returns the raw Port B output latch (`ORB`).
    #[inline]
    #[must_use]
    pub const fn port_b_latch(&self) -> u8 {
        self.b.out_latch
    }

    /// Returns `DDRA` (`1` = output, `0` = input).
    #[inline]
    #[must_use]
    pub const fn ddr_a(&self) -> u8 {
        self.a.ddr
    }

    /// Returns `DDRB` (`1` = output, `0` = input).
    #[inline]
    #[must_use]
    pub const fn ddr_b(&self) -> u8 {
        self.b.ddr
    }

    /// Returns `CRA` including its read-only IRQ flags (bits 7:6).
    #[inline]
    #[must_use]
    pub const fn cra(&self) -> u8 {
        self.a.ctl_read()
    }

    /// Returns `CRB` including its read-only IRQ flags (bits 7:6).
    #[inline]
    #[must_use]
    pub const fn crb(&self) -> u8 {
        self.b.ctl_read()
    }

    /// Returns `Some(level)` when `CA2` is configured as an output, or `None`
    /// when `CA2` is an input (pulled high internally).
    #[inline]
    #[must_use]
    pub const fn ca2_output(&self) -> Option<bool> {
        self.a.c2_output()
    }

    /// Returns `Some(level)` when `CB2` is configured as an output, or `None`
    /// when `CB2` is an input (high-impedance).
    #[inline]
    #[must_use]
    pub const fn cb2_output(&self) -> Option<bool> {
        self.b.c2_output()
    }

    // ---- Internal snapshot/diff helpers -----------------------------------

    #[inline]
    const fn port_a_read_value(&self) -> u8 {
        self.a.data_read_value() & !self.a_external_low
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

    fn diff(&self, before: Snapshot, pulse: StrobePulse) -> Outputs {
        let after = self.snapshot();
        Outputs {
            irq_a: (after.irq_a != before.irq_a).then_some(after.irq_a),
            irq_b: (after.irq_b != before.irq_b).then_some(after.irq_b),
            port_a: (after.port_a != before.port_a).then_some(after.port_a),
            port_b: (after.port_b != before.port_b).then_some(after.port_b),
            ca2: diff_c2(before.ca2, after.ca2, matches!(pulse, StrobePulse::Ca2)),
            cb2: diff_c2(before.cb2, after.cb2, matches!(pulse, StrobePulse::Cb2)),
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
        assert_eq!(
            pia.port_a_output(),
            PortOutput {
                value: 0xFF,
                ddr: 0x00
            }
        );
        assert_eq!(
            pia.port_b_output(),
            PortOutput {
                value: 0x00,
                ddr: 0x00
            }
        );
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
        assert_eq!(
            out.port_a,
            Some(PortOutput {
                value: 0xFF,
                ddr: 0x00
            })
        );
        assert_eq!(
            out.port_b,
            Some(PortOutput {
                value: 0x00,
                ddr: 0x00
            })
        );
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
        assert_eq!(
            out.port_a,
            Some(PortOutput {
                value: 0x0F,
                ddr: 0xF0
            })
        );
        assert_eq!(pia.peek(0), 0xF0);
        assert_eq!(pia.read(0), (0xF0, Outputs::default()));

        // Writing the same DDRA emits no change.
        assert!(!pia.write(0, 0xF0).any());

        // Select PRA/ORA.
        let _ = pia.write(1, 0x04);
        let out = pia.write(0, 0xA0);
        assert_eq!(
            out.port_a,
            Some(PortOutput {
                value: 0xAF,
                ddr: 0xF0
            })
        );
        assert_eq!(pia.peek(0), 0xAF);

        // Writing unchanged ORA emits no change.
        assert!(!pia.write(0, 0xA0).any());

        // External input on lower nibble affects read/peek, NOT port_a_output.
        pia.set_port_a_input(0x05);
        assert_eq!(pia.peek(0), 0xA5);
        assert_eq!(pia.read(0), (0xA5, Outputs::default()));
        assert_eq!(
            pia.port_a_output(),
            PortOutput {
                value: 0xAF,
                ddr: 0xF0
            }
        );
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
        assert_eq!(
            out.port_a,
            Some(PortOutput {
                value: 0x5A,
                ddr: 0xFF
            })
        );
    }

    #[test]
    fn port_b_mixed_direction_and_hi_z() {
        let mut pia = Pia6821::new();
        let out = pia.write(2, 0xF0); // DDRB = upper nibble outputs
        assert_eq!(
            out.port_b,
            Some(PortOutput {
                value: 0x00,
                ddr: 0xF0
            })
        );

        let _ = pia.write(3, 0x04); // select ORB/PRB
        let out = pia.write(2, 0xC3); // lower bits ignored on output pins
        assert_eq!(
            out.port_b,
            Some(PortOutput {
                value: 0xC0,
                ddr: 0xF0
            })
        );
        assert_eq!(pia.port_b_latch(), 0xC3);

        pia.set_port_b_input(0x05);
        assert_eq!(pia.peek(2), 0xC5);
        assert_eq!(pia.read(2), (0xC5, Outputs::default()));
    }

    #[test]
    fn drive_masks_exclude_pulled_up_and_high_impedance_inputs() {
        let mut pia = Pia6821::new();
        let _ = pia.write(0, 0xF0);
        let _ = pia.write(2, 0xF0);
        let _ = pia.write(1, 0x04);
        let _ = pia.write(3, 0x04);
        let a = pia.write(0, 0xA5).port_a.unwrap();
        let b = pia.write(2, 0xA5).port_b.unwrap();

        assert_eq!((a.value, b.value), (0xAF, 0xA0));
        for port in [a, b] {
            assert_eq!(port.driven_high(), 0xA0);
            assert_eq!(port.driven_low(), 0x50);
            assert_eq!(port.output_mask(), 0xF0);
            assert_eq!(port.input_mask(), 0x0F);
        }

        // Releasing the last outputs must clear both drive masks on each port.
        let _ = pia.write(1, 0);
        let _ = pia.write(3, 0);
        let a = pia.write(0, 0).port_a.unwrap();
        let b = pia.write(2, 0).port_b.unwrap();
        for port in [a, b] {
            assert_eq!(port.driven_high(), 0);
            assert_eq!(port.driven_low(), 0);
            assert_eq!(port.output_mask(), 0);
            assert_eq!(port.input_mask(), 0xFF);
        }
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
        assert_eq!(
            out.port_b,
            Some(PortOutput {
                value: 0xAB,
                ddr: 0xFF
            })
        );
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
        assert_eq!(
            out.port_b,
            Some(PortOutput {
                value: 0xCD,
                ddr: 0xFF
            })
        );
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
        assert_eq!(
            pia.port_a_output(),
            PortOutput {
                value: 0xFF,
                ddr: 0xFF
            }
        );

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

    #[test]
    fn register_address_mirroring_uses_low_two_bits() {
        let mut pia = Pia6821::new();

        // Mirrors of DDRA (0x04), CRA (0x05), DDRB (0xFE), CRB (0xFF).
        let _ = pia.write(0x04, 0xAA);
        let _ = pia.write(0x05, 0x04);
        let _ = pia.write(0xFE, 0x55);
        let _ = pia.write(0xFF, 0x04);

        assert_eq!(pia.ddr_a(), 0xAA);
        assert_eq!(pia.cra(), 0x04);
        assert_eq!(pia.ddr_b(), 0x55);
        assert_eq!(pia.crb(), 0x04);

        let _ = pia.write(0xFC, 0x82); // mirror of ORA (0)
        let _ = pia.write(0x06, 0x14); // mirror of ORB (2)
        assert_eq!(pia.peek(0x08), 0xD7); // (0x82 & 0xAA) | (0xFF & !0xAA)
        assert_eq!(pia.read(0x08).0, 0xD7);
        assert_eq!(pia.peek(0x0A), 0x14);
        assert_eq!(pia.read(0x0A).0, 0x14);
        assert_eq!(pia.peek(0x09), 0x04);
        assert_eq!(pia.peek(0x0B), 0x04);
    }

    #[test]
    fn switching_c2_to_output_deasserts_active_irq2_and_ignores_external_edges() {
        let mut pia = Pia6821::new();
        // Both ports: Cx2 input, falling edge, IRQx2 enabled, data selected.
        let _ = pia.write(1, 0x0C);
        let _ = pia.write(3, 0x0C);

        // Trigger active IRQA2 and IRQB2.
        assert_eq!(pia.set_ca2(false).irq_a, Some(true));
        assert_eq!(pia.set_cb2(false).irq_b, Some(true));
        assert!(pia.irq_a());
        assert!(pia.irq_b());

        // Switching CA2/CB2 to output mode clears IRQx2 and deasserts IRQA/IRQB.
        let out_a = pia.write(1, 0x3C);
        assert_eq!(out_a.irq_a, Some(false));
        assert_eq!(out_a.ca2, Some(ControlOutput::High));
        assert!(!pia.irq_a());
        assert_eq!(pia.cra() & IRQ2_FLAG, 0);

        let out_b = pia.write(3, 0x34);
        assert_eq!(out_b.irq_b, Some(false));
        assert_eq!(out_b.cb2, Some(ControlOutput::Low));
        assert!(!pia.irq_b());
        assert_eq!(pia.crb() & IRQ2_FLAG, 0);

        // External edges on CA2/CB2 while configured as outputs must not set IRQx2 or change pins.
        assert!(!pia.set_ca2(true).any());
        assert!(!pia.set_ca2(false).any());
        assert!(!pia.set_cb2(true).any());
        assert!(!pia.set_cb2(false).any());
        assert_eq!(pia.cra() & IRQ2_FLAG, 0);
        assert_eq!(pia.crb() & IRQ2_FLAG, 0);
        assert_eq!(pia.ca2_output(), Some(true));
        assert_eq!(pia.cb2_output(), Some(false));
    }

    #[test]
    fn simultaneous_irq1_and_irq2_masking_and_clearing() {
        let mut pia = Pia6821::new();
        // Port A: PRA selected, CA1 falling + IRQ1 enabled, CA2 input falling + IRQ2 enabled.
        let _ = pia.write(1, 0x0D);

        assert_eq!(pia.set_ca1(false).irq_a, Some(true));
        // Second IRQ source sets its flag without re-emitting irq_a (already asserted).
        let out = pia.set_ca2(false);
        assert_eq!(out.irq_a, None);
        assert_eq!(pia.cra() & (IRQ1_FLAG | IRQ2_FLAG), IRQ1_FLAG | IRQ2_FLAG);

        // Disabling IRQ1 keeps IRQA asserted because IRQ2 is still enabled and set.
        assert_eq!(pia.write(1, 0x0C).irq_a, None);
        assert!(pia.irq_a());

        // Reading PRA clears both flags and deasserts IRQA.
        let (_, out) = pia.read(0);
        assert_eq!(out.irq_a, Some(false));
        assert_eq!(pia.cra() & (IRQ1_FLAG | IRQ2_FLAG), 0);
        assert!(!pia.irq_a());
    }

    #[test]
    fn repeated_ca2_and_cb2_handshake_cycles() {
        let mut pia = Pia6821::new();
        // Configure Port A CA2 handshake once (falling CA1, IRQ1 enabled, PRA selected).
        assert_eq!(pia.write(1, 0x25).ca2, Some(ControlOutput::High));

        for _ in 0..3 {
            // PRA read clears IRQA1 and drives CA2 low.
            let (_, out) = pia.read(0);
            assert_eq!(out.ca2, Some(ControlOutput::Low));
            assert_eq!(pia.ca2_output(), Some(false));
            assert!(!pia.irq_a());

            // Return CA1 high (inactive), then pulse low (active) to restore CA2 high.
            assert!(!pia.set_ca1(true).any());
            let out = pia.set_ca1(false);
            assert_eq!(out.ca2, Some(ControlOutput::High));
            assert_eq!(out.irq_a, Some(true));
            assert_eq!(pia.ca2_output(), Some(true));
        }

        // Configure Port B CB2 handshake once (falling CB1, IRQ1 enabled, PRB selected).
        let _ = pia.write(2, 0xFF); // DDRB = all outputs
        assert_eq!(pia.write(3, 0x25).cb2, Some(ControlOutput::High));

        for cycle in 0..3u8 {
            let out = pia.write(2, 0x42);
            assert_eq!(out.cb2, Some(ControlOutput::Low));
            assert_eq!(pia.cb2_output(), Some(false));
            if cycle == 0 {
                assert_eq!(
                    out.port_b,
                    Some(PortOutput {
                        value: 0x42,
                        ddr: 0xFF
                    })
                );
            } else {
                // Rewriting the same byte still triggers CB2 strobe.
                assert_eq!(out.port_b, None);
            }

            // Active CB1 edge restores CB2 high and asserts IRQB1.
            assert!(!pia.set_cb1(true).any());
            let out = pia.set_cb1(false);
            assert_eq!(out.cb2, Some(ControlOutput::High));
            assert_eq!(out.irq_b, Some(true));
            assert_eq!(pia.cb2_output(), Some(true));

            // While IRQB1 is set, writing ORB leaves CB2 high.
            assert_eq!(pia.write(2, 0x42).cb2, None);
            assert_eq!(pia.cb2_output(), Some(true));

            // Reading PRB clears IRQB1 without altering CB2 so next cycle strobes again.
            let (_, out) = pia.read(2);
            assert_eq!(out.irq_b, Some(false));
            assert_eq!(out.cb2, None);
            assert_eq!(pia.cb2_output(), Some(true));
        }
    }

    #[test]
    fn port_a_external_low_is_preserved_across_reset() {
        let mut pia = Pia6821::new();
        pia.set_port_a_external_low(0x0F);

        let _ = pia.reset();
        let _ = pia.write(0, 0xFF); // DDRA = outputs
        let _ = pia.write(1, 0x04); // select ORA/PRA
        let _ = pia.write(0, 0xFF); // drive all outputs high
        assert_eq!(pia.peek(0), 0xF0);
    }

    #[test]
    fn outputs_any_detects_each_field() {
        assert!(!Outputs::default().any());
        assert!(
            Outputs {
                irq_a: Some(true),
                ..Outputs::default()
            }
            .any()
        );
        assert!(
            Outputs {
                irq_b: Some(false),
                ..Outputs::default()
            }
            .any()
        );
        assert!(
            Outputs {
                port_a: Some(PortOutput { value: 0, ddr: 0 }),
                ..Outputs::default()
            }
            .any()
        );
        assert!(
            Outputs {
                port_b: Some(PortOutput { value: 0, ddr: 0 }),
                ..Outputs::default()
            }
            .any()
        );
        assert!(
            Outputs {
                ca2: Some(ControlOutput::Low),
                ..Outputs::default()
            }
            .any()
        );
        assert!(
            Outputs {
                cb2: Some(ControlOutput::PulseLow),
                ..Outputs::default()
            }
            .any()
        );
    }
}
