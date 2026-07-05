//! Motorola 6821 / 6820 PIA (Peripheral Interface Adapter) emulation.
//!
//! Provides two independent 8-bit bidirectional I/O ports (A and B), each with a
//! data register, data-direction register, control register, and two
//! interrupt-generating control pins (Cx1 / Cx2).
//!
//! # Design
//!
//! Rather than relying on callbacks, every operation that has observable side-effects
//! returns an [`Outputs`] value. The caller inspects whichever fields are `Some` and
//! propagates the changes to the rest of the emulated system. This is allocation-free
//! after construction and avoids borrow-checker friction common with closure-based
//! callback designs.
//!
//! # Quick start
//!
//! ```
//! use mc6821_pia::Pia6821;
//!
//! let mut pia = Pia6821::new();
//! let _init = pia.reset();
//!
//! // CPU configures port A as all-outputs (write CRA bit2=0, DDR=0xFF, CRA bit2=1)
//! pia.write(0x01, 0x00);        // CRA: select DDR-A
//! let out = pia.write(0x00, 0xFF); // DDR-A: all outputs → notifies port_a
//! assert!(out.port_a.is_some());
//! pia.write(0x01, 0x04);        // CRA: select port register
//!
//! // CPU writes to port A
//! let out = pia.write(0x00, 0xAB);
//! assert_eq!(out.port_a, Some(0xAB));
//! ```

// IRQ flag bits embedded in the control register (read-only from the CPU side).
const IRQ1_FLAG: u8 = 0x80;
const IRQ2_FLAG: u8 = 0x40;

// Only the lower 6 bits of the control register are CPU-writable.
const CTL_WRITE_MASK: u8 = 0x3f;

// ---- Control-register bit helpers -----------------------------------------
// These map directly to the bit descriptions in the MC6821 data sheet.
#[inline]
fn irq1_enabled(c: u8) -> bool {
    c & 0x01 != 0
}
#[inline]
fn c1_low_to_high(c: u8) -> bool {
    c & 0x02 != 0
}
#[inline]
fn output_selected(c: u8) -> bool {
    c & 0x04 != 0
}
#[inline]
fn irq2_enabled(c: u8) -> bool {
    c & 0x08 != 0
}
#[inline]
fn strobe_e_reset(c: u8) -> bool {
    c & 0x08 != 0
}
#[inline]
fn strobe_c1_reset(c: u8) -> bool {
    c & 0x08 == 0
}
#[inline]
fn c2_set(c: u8) -> bool {
    c & 0x08 != 0
}
#[inline]
fn c2_low_to_high(c: u8) -> bool {
    c & 0x10 != 0
}
#[inline]
fn c2_set_mode(c: u8) -> bool {
    c & 0x10 != 0
}
#[inline]
fn c2_strobe_mode(c: u8) -> bool {
    c & 0x10 == 0
}
#[inline]
fn c2_output(c: u8) -> bool {
    c & 0x20 != 0
}
#[inline]
fn c2_input(c: u8) -> bool {
    c & 0x20 == 0
}
// ---------------------------------------------------------------------------

/// Observable outputs produced by a PIA operation.
///
/// Each field is `Some(value)` only when the corresponding output **changed** and
/// requires the system integrator to act.  Unset fields (`None` / `false`) need no
/// action.
///
/// Apply the outputs to your emulated system before returning control to the CPU.
///
/// ```
/// use mc6821_pia::{Pia6821, Outputs};
///
/// let mut pia = Pia6821::new();
/// let _init   = pia.reset();
///
/// let out = pia.ca1_w(true);
/// if let Some(irq) = out.irq_a {
///     // Drive the CPU IRQ line accordingly
///     let _ = irq; // irq == true → asserted
/// }
/// ```
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Outputs {
    /// New IRQ-A output state; `true` = asserted (line pulled low toward CPU).
    pub irq_a: Option<bool>,
    /// New IRQ-B output state.
    pub irq_b: Option<bool>,
    /// New value driven onto Port A pins.
    /// Bits set in the DDR are outputs; input bits reflect pull-ups or external data.
    pub port_a: Option<u8>,
    /// New CA2 output pin state (meaningful when CA2 is in output mode).
    pub ca2: Option<bool>,
    /// `true` when CA2 produced a brief low pulse that immediately returned high
    /// (strobe-E-reset mode).  `ca2` holds the final (high) state; the caller must
    /// also generate a falling edge.
    pub ca2_pulsed: bool,
    /// New Port B output value and DDR mask: `(data, ddr_mask)`.
    /// Only bits set in `ddr_mask` are actively driven; others are high-impedance.
    pub port_b: Option<(u8, u8)>,
    /// New CB2 output pin state (meaningful when CB2 is in output mode).
    pub cb2: Option<bool>,
    /// `true` when CB2 produced a brief low pulse (strobe-E-reset mode),
    /// same semantics as `ca2_pulsed`.
    pub cb2_pulsed: bool,
}

impl Outputs {
    /// Returns `true` if any output field requires action.
    #[inline]
    pub fn any(&self) -> bool {
        self.irq_a.is_some()
            || self.irq_b.is_some()
            || self.port_a.is_some()
            || self.ca2.is_some()
            || self.ca2_pulsed
            || self.port_b.is_some()
            || self.cb2.is_some()
            || self.cb2_pulsed
    }
}

// ---------------------------------------------------------------------------

/// Motorola 6821 / 6820 PIA emulation.
///
/// See the [crate-level documentation](crate) for usage.
pub struct Pia6821 {
    // ---- Port A ---------------------------------------------------------
    /// External data latched on Port A input pins (set via [`porta_w`](Self::porta_w)).
    in_a: u8,
    in_ca1: bool,
    in_ca2: bool,
    /// CPU output latch for Port A.
    out_a: u8,
    /// CA2 output latch (used when CA2 is in output mode).
    out_ca2: bool,
    /// Data Direction Register A: 1 = output, 0 = input.
    ddr_a: u8,
    /// Control Register A (bits 0–5 R/W; bits 6–7 are hardware-set IRQ flags).
    ctl_a: u8,
    irq_a1: bool,
    irq_a2: bool,
    irq_a_state: bool,

    // ---- Port B ---------------------------------------------------------
    in_b: u8,
    in_cb1: bool,
    in_cb2: bool,
    out_b: u8,
    out_cb2: bool,
    /// Previous high-impedance state of CB2 used to detect output-mode transitions.
    last_out_cb2_z: bool,
    ddr_b: u8,
    ctl_b: u8,
    irq_b1: bool,
    irq_b2: bool,
    irq_b_state: bool,

    /// Bitmask of Port A *output* pins that external devices can override.
    /// When a bit is set here, reading Port A returns the external input value on
    /// that pin even when the DDR marks it as an output.
    a_input_overrides_output_mask: u8,
}

impl Pia6821 {
    /// Creates a new PIA instance with power-on defaults.
    ///
    /// Call [`reset`](Self::reset) to initialise and obtain the initial output states
    /// before integrating the PIA into your system.
    pub fn new() -> Self {
        Pia6821 {
            // Port A has internal pull-ups → pins float high when undriven.
            in_a: 0xff,
            in_ca1: true,
            in_ca2: true,
            out_a: 0,
            out_ca2: false,
            ddr_a: 0,
            ctl_a: 0,
            irq_a1: false,
            irq_a2: false,
            irq_a_state: false,

            in_b: 0,
            in_cb1: false,
            in_cb2: false,
            out_b: 0,
            out_cb2: false,
            last_out_cb2_z: false,
            ddr_b: 0,
            ctl_b: 0,
            irq_b1: false,
            irq_b2: false,
            irq_b_state: false,

            a_input_overrides_output_mask: 0,
        }
    }

    /// Resets the PIA to its power-on state.
    ///
    /// Both ports become all-inputs, all IRQ flags clear, and interrupts are
    /// disabled.  Returns the [`Outputs`] that represent the post-reset pin states
    /// so the caller can initialise connected peripherals:
    ///
    /// - IRQ lines are deasserted.
    /// - Port A is driven to `0xFF` (all pull-ups).
    /// - CA2 is released high.
    /// - Port B is high-impedance (DDR mask `0x00`).
    pub fn reset(&mut self) -> Outputs {
        let mut out = Outputs::default();

        self.out_a = 0;
        self.out_ca2 = false;
        self.ddr_a = 0;
        self.ctl_a = 0;
        self.irq_a1 = false;
        self.irq_a2 = false;

        self.out_b = 0;
        self.out_cb2 = false;
        self.last_out_cb2_z = false;
        self.ddr_b = 0;
        self.ctl_b = 0;
        self.irq_b1 = false;
        self.irq_b2 = false;

        if self.irq_a_state {
            self.irq_a_state = false;
            out.irq_a = Some(false);
        }
        if self.irq_b_state {
            self.irq_b_state = false;
            out.irq_b = Some(false);
        }

        // Port A: all inputs → internal pull-ups hold pins high.
        out.port_a = Some(0xff);
        // CA2 released / pulled up.
        out.ca2 = Some(true);
        // Port B: all high-impedance (DDR mask 0x00).
        out.port_b = Some((0x00, 0x00));

        out
    }

    // ---- CPU bus interface -----------------------------------------------

    /// Reads a PIA register (RS1:RS0 = `addr` bits 1:0).
    ///
    /// Reading a port register clears the IRQ flags for that port and may assert
    /// or deassert the IRQ line. CA2/CB2 strobe modes are also advanced here.
    /// Returns the register value together with any resulting [`Outputs`].
    pub fn read(&mut self, addr: u8) -> (u8, Outputs) {
        let mut out = Outputs::default();
        let data = match addr & 0x03 {
            0x00 => {
                if output_selected(self.ctl_a) {
                    self.port_a_r(&mut out)
                } else {
                    self.ddr_a
                }
            }
            0x01 => self.control_a_r(),
            0x02 => {
                if output_selected(self.ctl_b) {
                    self.port_b_r(&mut out)
                } else {
                    self.ddr_b
                }
            }
            0x03 => self.control_b_r(),
            _ => unreachable!(),
        };
        (data, out)
    }

    /// Writes `data` to a PIA register (RS1:RS0 = `addr` bits 1:0).
    ///
    /// Returns any [`Outputs`] that must be propagated to the system.
    pub fn write(&mut self, addr: u8, data: u8) -> Outputs {
        let mut out = Outputs::default();
        match addr & 0x03 {
            0x00 => {
                if output_selected(self.ctl_a) {
                    self.port_a_w(data, &mut out);
                } else {
                    self.ddr_a_w(data, &mut out);
                }
            }
            0x01 => self.control_a_w(data, &mut out),
            0x02 => {
                if output_selected(self.ctl_b) {
                    self.port_b_w(data, &mut out);
                } else {
                    self.ddr_b_w(data, &mut out);
                }
            }
            0x03 => self.control_b_w(data, &mut out),
            _ => unreachable!(),
        }
        out
    }

    // ---- External pin drivers -------------------------------------------

    /// Drives all Port A input pins from an external peripheral.
    ///
    /// The value is latched and used the next time the CPU reads Port A.
    /// Only bits configured as inputs (DDR bit = 0) affect the read value.
    #[inline]
    pub fn porta_w(&mut self, data: u8) {
        self.in_a = data;
    }

    /// Drives a single Port A input line (0–7).
    #[inline]
    pub fn write_porta_line(&mut self, line: u8, state: bool) {
        debug_assert!(line < 8);
        let mask = 1u8 << line;
        if state {
            self.in_a |= mask;
        } else {
            self.in_a &= !mask;
        }
    }

    /// Drives the CA1 input pin.
    ///
    /// If the transition matches the configured active edge, IRQ-A1 is set and the
    /// IRQ-A line may be asserted.  In CA2 strobe-C1-reset mode a pending strobe low
    /// is also released here.
    pub fn ca1_w(&mut self, state: bool) -> Outputs {
        let mut out = Outputs::default();
        if self.in_ca1 != state && state == c1_low_to_high(self.ctl_a) {
            self.irq_a1 = true;
            self.update_interrupts(&mut out);

            // Release a pending CA2 strobe low if configured for C1 reset.
            if c2_output(self.ctl_a)
                && c2_strobe_mode(self.ctl_a)
                && strobe_c1_reset(self.ctl_a)
                && !self.out_ca2
            {
                self.out_ca2 = true;
                out.ca2 = Some(true);
            }
        }
        self.in_ca1 = state;
        out
    }

    /// Drives the CA2 input pin.
    ///
    /// Only has effect when CA2 is configured as an input (control bit 5 = 0).
    pub fn ca2_w(&mut self, state: bool) -> Outputs {
        let mut out = Outputs::default();
        if c2_input(self.ctl_a) && self.in_ca2 != state && state == c2_low_to_high(self.ctl_a) {
            self.irq_a2 = true;
            self.update_interrupts(&mut out);
        }
        self.in_ca2 = state;
        out
    }

    /// Drives all Port B input pins from an external peripheral.
    #[inline]
    pub fn portb_w(&mut self, data: u8) {
        self.in_b = data;
    }

    /// Drives a single Port B input line (0–7).
    #[inline]
    pub fn write_portb_line(&mut self, line: u8, state: bool) {
        debug_assert!(line < 8);
        let mask = 1u8 << line;
        if state {
            self.in_b |= mask;
        } else {
            self.in_b &= !mask;
        }
    }

    /// Drives the CB1 input pin.
    ///
    /// If the transition matches the configured active edge, IRQ-B1 is set and the
    /// IRQ-B line may be asserted.
    ///
    /// Note: in CB2 strobe-C1-reset mode the strobe is released when the CPU *reads*
    /// Port B (clearing IRQ-B1), not immediately on CB1 transition.
    pub fn cb1_w(&mut self, state: bool) -> Outputs {
        let mut out = Outputs::default();
        if self.in_cb1 != state && state == c1_low_to_high(self.ctl_b) {
            self.irq_b1 = true;
            self.update_interrupts(&mut out);
        }
        self.in_cb1 = state;
        out
    }

    /// Drives the CB2 input pin.
    ///
    /// Only has effect when CB2 is configured as an input (control bit 5 = 0).
    pub fn cb2_w(&mut self, state: bool) -> Outputs {
        let mut out = Outputs::default();
        if c2_input(self.ctl_b) && self.in_cb2 != state && state == c2_low_to_high(self.ctl_b) {
            self.irq_b2 = true;
            self.update_interrupts(&mut out);
        }
        self.in_cb2 = state;
        out
    }

    // ---- Output pin readback --------------------------------------------

    /// Returns the value currently driven on Port A pins (output bits from the latch;
    /// input bits reflect pull-ups or overridden external values).
    #[inline]
    pub fn a_output(&self) -> u8 {
        self.get_out_a_value()
    }

    /// Returns the value currently driven on Port B output pins.
    /// Input pins (DDR = 0) are high-impedance and read as `0`.
    #[inline]
    pub fn b_output(&self) -> u8 {
        self.get_out_b_value()
    }

    /// Returns the current CA2 output state.
    #[inline]
    pub fn ca2_output(&self) -> bool {
        self.out_ca2
    }

    /// Returns the CA2 pin state accounting for the internal pull-up:
    /// always `true` when CA2 is configured as an input.
    #[inline]
    pub fn ca2_output_z(&self) -> bool {
        self.out_ca2 || c2_input(self.ctl_a)
    }

    /// Returns the current CB2 output state.
    #[inline]
    pub fn cb2_output(&self) -> bool {
        self.out_cb2
    }

    /// Returns `true` when CB2 is in high-impedance (input) mode.
    #[inline]
    pub fn cb2_output_z(&self) -> bool {
        !c2_output(self.ctl_b)
    }

    /// Returns the current IRQ-A line state (`true` = asserted).
    #[inline]
    pub fn irq_a_state(&self) -> bool {
        self.irq_a_state
    }

    /// Returns the current IRQ-B line state.
    #[inline]
    pub fn irq_b_state(&self) -> bool {
        self.irq_b_state
    }

    /// Returns a bitmask of Port B pins that are high-impedance inputs (DDR bit = 0).
    #[inline]
    pub fn port_b_z_mask(&self) -> u8 {
        !self.ddr_b
    }

    /// Configures which Port A *output* pins may be overridden by external devices.
    ///
    /// Bits set in `mask` cause the external input value to be returned when the CPU
    /// reads Port A on those pins, even when the DDR marks them as outputs.  Useful
    /// for modelling open-drain or bus-shared configurations.
    #[inline]
    pub fn set_a_input_overrides_output_mask(&mut self, mask: u8) {
        self.a_input_overrides_output_mask = mask;
    }

    // ---- Private helpers ------------------------------------------------

    /// Computes the value the CPU sees when it reads Port A.
    #[inline]
    fn get_in_a_value(&self) -> u8 {
        let ext = self.in_a;
        // Input pins: external data (pulled high if undriven).
        // Output pins: output latch, unless overridden by an external driver.
        (!self.ddr_a & ext)
            | (self.ddr_a & self.out_a & !self.a_input_overrides_output_mask)
            | (self.ddr_a & ext & self.a_input_overrides_output_mask)
    }

    /// Computes the value the CPU sees when it reads Port B.
    #[inline]
    fn get_in_b_value(&self) -> u8 {
        if self.ddr_b == 0xff {
            // All outputs: the output latch is returned directly.
            self.out_b
        } else {
            // Output bits: latch. Input bits: external pin data.
            (self.out_b & self.ddr_b) | (self.in_b & !self.ddr_b)
        }
    }

    /// Computes the effective Port A value to drive on the output pins.
    #[inline]
    fn get_out_a_value(&self) -> u8 {
        if self.ddr_a == 0xff {
            self.out_a
        } else {
            // Output pins driven by latch; input pins reflect external / pull-up.
            (self.out_a & self.ddr_a) | (self.get_in_a_value() & !self.ddr_a)
        }
    }

    /// Computes the effective Port B value to drive on the output pins.
    /// Input pins are high-impedance; represented as `0` for backwards compatibility.
    #[inline]
    fn get_out_b_value(&self) -> u8 {
        self.out_b & self.ddr_b
    }

    /// Recomputes both IRQ output lines and records any state changes in `out`.
    fn update_interrupts(&mut self, out: &mut Outputs) {
        let new_a = (self.irq_a1 && irq1_enabled(self.ctl_a))
            || (self.irq_a2 && irq2_enabled(self.ctl_a) && c2_input(self.ctl_a));
        if new_a != self.irq_a_state {
            self.irq_a_state = new_a;
            out.irq_a = Some(new_a);
        }

        let new_b = (self.irq_b1 && irq1_enabled(self.ctl_b))
            || (self.irq_b2 && irq2_enabled(self.ctl_b) && c2_input(self.ctl_b));
        if new_b != self.irq_b_state {
            self.irq_b_state = new_b;
            out.irq_b = Some(new_b);
        }
    }

    /// Updates the CA2 output latch and records the change.
    /// CA2 always notifies on every call (no change-detection), matching the
    /// reference implementation's callback behaviour.
    #[inline]
    fn set_out_ca2(&mut self, state: bool, out: &mut Outputs) {
        self.out_ca2 = state;
        out.ca2 = Some(state);
    }

    /// Updates the CB2 output latch.  Change-detection is applied: the output is only
    /// recorded when the driven value or the high-impedance state actually changes.
    fn set_out_cb2(&mut self, state: bool, out: &mut Outputs) {
        let z_new = self.cb2_output_z();
        if state != self.out_cb2 || z_new != self.last_out_cb2_z {
            let z_was = self.last_out_cb2_z;
            self.out_cb2 = state;
            self.last_out_cb2_z = z_new;
            if !z_new {
                // CB2 is actively driven.
                out.cb2 = Some(state);
            } else if z_was != z_new {
                // CB2 just transitioned to high-impedance: release / pull-up.
                out.cb2 = Some(true);
            }
        }
    }

    // ---- Register read implementations ----------------------------------

    fn port_a_r(&mut self, out: &mut Outputs) -> u8 {
        let ret = self.get_in_a_value();

        // Reading Port A implicitly clears both IRQ-A flags.
        self.irq_a1 = false;
        self.irq_a2 = false;
        self.update_interrupts(out);

        // CA2 strobe on Port A read (output + strobe mode only).
        if c2_output(self.ctl_a) && c2_strobe_mode(self.ctl_a) && self.out_ca2 {
            self.out_ca2 = false;
            if strobe_e_reset(self.ctl_a) {
                // Strobe-E: CA2 pulses low and immediately returns high.
                self.out_ca2 = true;
                out.ca2 = Some(true);
                out.ca2_pulsed = true;
            } else {
                // Strobe-C1: CA2 stays low until an active CA1 transition.
                out.ca2 = Some(false);
            }
        }

        ret
    }

    fn port_b_r(&mut self, out: &mut Outputs) -> u8 {
        let ret = self.get_in_b_value();

        // CB2 strobe-C1-reset: reading Port B clears IRQ-B1, and if CB2 is in
        // write-strobe / C1-reset mode the strobe is released here (unlike Port A
        // where CA2 is released immediately on CA1 transition).
        if self.irq_b1
            && c2_output(self.ctl_b)
            && c2_strobe_mode(self.ctl_b)
            && strobe_c1_reset(self.ctl_b)
        {
            self.set_out_cb2(true, out);
        }

        // Reading Port B implicitly clears both IRQ-B flags.
        self.irq_b1 = false;
        self.irq_b2 = false;
        self.update_interrupts(out);

        ret
    }

    fn control_a_r(&self) -> u8 {
        let mut ret = self.ctl_a;
        if self.irq_a1 {
            ret |= IRQ1_FLAG;
        }
        if self.irq_a2 && c2_input(self.ctl_a) {
            ret |= IRQ2_FLAG;
        }
        ret
    }

    fn control_b_r(&self) -> u8 {
        let mut ret = self.ctl_b;
        if self.irq_b1 {
            ret |= IRQ1_FLAG;
        }
        if self.irq_b2 && c2_input(self.ctl_b) {
            ret |= IRQ2_FLAG;
        }
        ret
    }

    // ---- Register write implementations ---------------------------------

    fn port_a_w(&mut self, data: u8, out: &mut Outputs) {
        self.out_a = data;
        out.port_a = Some(self.get_out_a_value());
    }

    fn ddr_a_w(&mut self, data: u8, out: &mut Outputs) {
        if self.ddr_a != data {
            self.ddr_a = data;
            out.port_a = Some(self.get_out_a_value());
        }
    }

    fn port_b_w(&mut self, data: u8, out: &mut Outputs) {
        self.out_b = data;
        out.port_b = Some((self.get_out_b_value(), self.ddr_b));

        // CB2 write-strobe: goes low on every CPU write to Port B when in strobe mode.
        // Mirrors the reference implementation which checks only c2_strobe_mode (not
        // c2_output); set_out_cb2 suppresses the external notification when CB2 is
        // in high-impedance input mode.
        if c2_strobe_mode(self.ctl_b) {
            let was_low = !self.out_cb2;
            self.set_out_cb2(false, out);
            if strobe_e_reset(self.ctl_b) {
                // Strobe-E: CB2 pulses low and immediately returns high.
                let pulsed = !was_low; // only a pulse if it actually went low
                self.set_out_cb2(true, out);
                if pulsed {
                    out.cb2_pulsed = true;
                }
            }
        }
    }

    fn ddr_b_w(&mut self, data: u8, out: &mut Outputs) {
        if self.ddr_b != data {
            self.ddr_b = data;
            out.port_b = Some((self.get_out_b_value(), self.ddr_b));
        }
    }

    fn control_a_w(&mut self, data: u8, out: &mut Outputs) {
        let data = data & CTL_WRITE_MASK;
        let ca2_was_output = c2_output(self.ctl_a);
        self.ctl_a = data;

        if c2_output(self.ctl_a) {
            let target = if c2_set_mode(self.ctl_a) {
                c2_set(self.ctl_a) // set/reset mode: bit 3 is the output value
            } else {
                true // strobe mode: output idles high
            };
            if !ca2_was_output || self.out_ca2 != target {
                self.set_out_ca2(target, out);
            }
        } else if ca2_was_output {
            // CA2 transitioned from output to input: release (pull-up → high).
            out.ca2 = Some(true);
        }

        self.update_interrupts(out);
    }

    fn control_b_w(&mut self, data: u8, out: &mut Outputs) {
        let data = data & CTL_WRITE_MASK;
        self.ctl_b = data;

        // Always update CB2 state when control register changes (mirrors reference).
        let cb2_state = if c2_set_mode(self.ctl_b) {
            c2_set(self.ctl_b) // set/reset mode: bit 3 is the value
        } else {
            true // strobe mode: output idles high
        };
        self.set_out_cb2(cb2_state, out);

        self.update_interrupts(out);
    }
}

impl Default for Pia6821 {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn fresh() -> Pia6821 {
        let mut pia = Pia6821::new();
        pia.reset();
        pia
    }

    // ---- Reset -----------------------------------------------------------

    #[test]
    fn reset_clears_state() {
        let mut pia = Pia6821::new();
        let out = pia.reset();
        assert_eq!(out.port_a, Some(0xff), "port A pull-ups");
        assert_eq!(out.ca2, Some(true), "CA2 released");
        assert_eq!(out.port_b, Some((0x00, 0x00)), "port B hi-Z");
        assert!(!pia.irq_a_state());
        assert!(!pia.irq_b_state());
    }

    // ---- DDR / port selection --------------------------------------------

    #[test]
    fn ddr_select_via_control_bit2() {
        let mut pia = fresh();

        // Control bit 2 = 0 → DDR selected at address 0.
        pia.write(0x01, 0x00);
        pia.write(0x00, 0xf0); // write DDR-A: upper nibble = outputs
        let (ddr, _) = pia.read(0x00);
        assert_eq!(ddr, 0xf0);

        // Control bit 2 = 1 → Port register selected.
        pia.write(0x01, 0x04);
        let (port, _) = pia.read(0x00);
        // Output pins (F0) read output latch (0); input pins (0F) read pull-ups (F).
        assert_eq!(port & 0x0f, 0x0f, "input pins pull high");
        assert_eq!(port & 0xf0, 0x00, "output pins reflect latch");
    }

    // ---- Port A read / write --------------------------------------------

    #[test]
    fn port_a_all_outputs() {
        let mut pia = fresh();
        pia.write(0x01, 0x00); // CRA: select DDR-A
        let out = pia.write(0x00, 0xff); // write DDR-A → all outputs; triggers port_a
        assert!(out.port_a.is_some(), "DDR write should notify port A");

        pia.write(0x01, 0x04); // CRA: select port register
        let out = pia.write(0x00, 0xab);
        assert_eq!(out.port_a, Some(0xab));
        assert_eq!(pia.a_output(), 0xab);
    }

    #[test]
    fn port_a_mixed_direction() {
        let mut pia = fresh();
        pia.write(0x01, 0x00);
        pia.write(0x00, 0xf0); // upper nibble outputs, lower nibble inputs
        pia.write(0x01, 0x04);

        // Drive lower nibble from outside.
        pia.porta_w(0x05);
        let (val, _) = pia.read(0x00);
        assert_eq!(val & 0x0f, 0x05, "input bits reflect external data");
        assert_eq!(val & 0xf0, 0x00, "output bits reflect latch (zero)");
    }

    #[test]
    fn port_a_input_overrides_output() {
        let mut pia = fresh();
        pia.write(0x01, 0x00);
        pia.write(0x00, 0xff); // all outputs
        pia.write(0x01, 0x04);
        pia.write(0x00, 0xff); // drive all outputs high

        // Allow bits 3:0 to be overridden externally.
        pia.set_a_input_overrides_output_mask(0x0f);
        pia.porta_w(0x00); // external drives lower nibble low

        let (val, _) = pia.read(0x00);
        assert_eq!(val & 0x0f, 0x00, "override mask: external wins");
        assert_eq!(val & 0xf0, 0xf0, "non-override bits: latch wins");
    }

    // ---- Port B read / write --------------------------------------------

    #[test]
    fn port_b_all_outputs() {
        let mut pia = fresh();
        pia.write(0x03, 0x00); // select DDR-B
        pia.write(0x02, 0xff); // all outputs
        pia.write(0x03, 0x04); // select port

        let out = pia.write(0x02, 0xcd);
        assert_eq!(out.port_b, Some((0xcd, 0xff)));
        assert_eq!(pia.b_output(), 0xcd);
    }

    #[test]
    fn port_b_reads_output_latch_when_all_output() {
        let mut pia = fresh();
        pia.write(0x03, 0x00);
        pia.write(0x02, 0xff);
        pia.write(0x03, 0x04);
        pia.write(0x02, 0x55);

        let (val, _) = pia.read(0x02);
        assert_eq!(val, 0x55, "all-output port B returns latch");
    }

    #[test]
    fn port_b_mixed_reads_external_on_input_pins() {
        let mut pia = fresh();
        pia.write(0x03, 0x00);
        pia.write(0x02, 0xf0); // upper nibble outputs
        pia.write(0x03, 0x04);
        pia.write(0x02, 0xf0); // drive outputs high
        pia.portb_w(0x05); // external drives all pins

        let (val, _) = pia.read(0x02);
        assert_eq!(val & 0x0f, 0x05, "input pins reflect external");
        assert_eq!(val & 0xf0, 0xf0, "output pins reflect latch");
    }

    // ---- CA1 interrupt --------------------------------------------------

    #[test]
    fn ca1_irq_high_to_low_edge() {
        let mut pia = fresh();
        // CRA: IRQ1 enabled, active on H→L (bit1=0, bit0=1)
        pia.write(0x01, 0x04 | 0x01);

        // No IRQ on H→H (same state)
        let out = pia.ca1_w(true);
        assert_eq!(out.irq_a, None);

        // IRQ on H→L transition
        let out = pia.ca1_w(false);
        assert_eq!(out.irq_a, Some(true), "IRQ-A asserted on H→L");
        assert!(pia.irq_a_state());

        // Control register should show IRQ1 flag set.
        let (ctrl, _) = pia.read(0x01);
        assert_ne!(ctrl & IRQ1_FLAG, 0, "IRQ1 flag in CRA");
    }

    #[test]
    fn ca1_irq_low_to_high_edge() {
        let mut pia = fresh();
        // CRA: IRQ1 enabled, active on L→H (bit1=1, bit0=1)
        pia.write(0x01, 0x04 | 0x03);
        pia.ca1_w(false); // start low

        let out = pia.ca1_w(true); // L→H transition
        assert_eq!(out.irq_a, Some(true));
    }

    #[test]
    fn ca1_irq_cleared_by_port_a_read() {
        let mut pia = fresh();
        pia.write(0x01, 0x04 | 0x01); // IRQ1 enabled, H→L
        pia.ca1_w(false); // assert IRQ
        assert!(pia.irq_a_state());

        let (_, out) = pia.read(0x00); // read port A
        assert_eq!(out.irq_a, Some(false), "IRQ-A deasserted after port A read");
        assert!(!pia.irq_a_state());
    }

    // ---- CA2 as interrupt input -----------------------------------------

    #[test]
    fn ca2_irq_when_configured_as_input() {
        let mut pia = fresh();
        // CRA: bit5=0 (CA2 input), bit3=1 (IRQ2 enabled), bit0=1 (IRQ1 enabled), bit2=1
        pia.write(0x01, 0x04 | 0x01 | 0x08); // CA2 input, IRQ2 enabled, H→L (bit4=0)

        let out = pia.ca2_w(false); // H→L on CA2
        assert_eq!(out.irq_a, Some(true), "IRQ-A asserted via CA2");

        // Control register should show IRQ2 flag.
        let (ctrl, _) = pia.read(0x01);
        assert_ne!(ctrl & IRQ2_FLAG, 0);
    }

    #[test]
    fn ca2_irq_not_fired_when_output() {
        let mut pia = fresh();
        // CRA: bit5=1 → CA2 is output; CA2 transitions should not trigger IRQ.
        pia.write(0x01, 0x04 | 0x20 | 0x09); // CA2 output, set mode, bit3=1
        let out = pia.ca2_w(false);
        assert_eq!(out.irq_a, None, "CA2 in output mode must not trigger IRQ");
    }

    // ---- CA2 as output (set/reset mode) ---------------------------------

    #[test]
    fn ca2_set_mode_output() {
        let mut pia = fresh();
        // CRA: bit5=1 (output), bit4=1 (set mode), bit3=1 (set), bit2=1
        pia.write(0x01, 0x04 | 0x20 | 0x10 | 0x08);
        assert!(pia.ca2_output(), "CA2 should be set high");

        // Now clear: bit3=0
        let out = pia.write(0x01, 0x04 | 0x20 | 0x10);
        assert_eq!(out.ca2, Some(false), "CA2 set low via control write");
        assert!(!pia.ca2_output());
    }

    // ---- CA2 as output (strobe-C1-reset mode) ---------------------------

    #[test]
    fn ca2_strobe_c1_reset_mode() {
        let mut pia = fresh();
        // CRA: CA2 output (bit5=1), strobe mode (bit4=0), C1-reset (bit3=0)
        pia.write(0x01, 0x04 | 0x20 | 0x01); // also enable IRQ1
        assert!(pia.ca2_output(), "CA2 idles high in strobe mode");

        // Reading port A drives CA2 low.
        let (_, out) = pia.read(0x00);
        assert_eq!(out.ca2, Some(false), "CA2 goes low on port A read");
        assert!(!pia.ca2_output());

        // CA1 active transition (H→L) releases the strobe.
        let out = pia.ca1_w(false);
        assert_eq!(out.ca2, Some(true), "CA2 released by CA1 transition");
        assert!(pia.ca2_output());
    }

    // ---- CA2 as output (strobe-E-reset mode) ----------------------------

    #[test]
    fn ca2_strobe_e_reset_mode() {
        let mut pia = fresh();
        // CRA: CA2 output, strobe mode (bit4=0), E-reset (bit3=1)
        pia.write(0x01, 0x04 | 0x20 | 0x08);
        assert!(pia.ca2_output(), "CA2 idles high");

        let (_, out) = pia.read(0x00);
        // CA2 should have pulsed low then immediately returned high.
        assert_eq!(out.ca2, Some(true), "final CA2 state is high after E-reset");
        assert!(out.ca2_pulsed, "CA2 pulsed flag set");
        assert!(pia.ca2_output(), "CA2 output latch high");
    }

    // ---- CB1 interrupt --------------------------------------------------

    #[test]
    fn cb1_irq_default_high_to_low() {
        let mut pia = fresh();
        // CRB: IRQ1 enabled (bit0=1), H→L (bit1=0), port selected (bit2=1)
        pia.write(0x03, 0x04 | 0x01);
        pia.cb1_w(true); // start high

        let out = pia.cb1_w(false); // H→L
        assert_eq!(out.irq_b, Some(true), "IRQ-B asserted on CB1 H→L");
    }

    #[test]
    fn cb1_irq_cleared_by_port_b_read() {
        let mut pia = fresh();
        pia.write(0x03, 0x04 | 0x01);
        pia.cb1_w(true);
        pia.cb1_w(false);
        assert!(pia.irq_b_state());

        let (_, out) = pia.read(0x02);
        assert_eq!(out.irq_b, Some(false), "IRQ-B cleared on port B read");
    }

    // ---- CB2 as output (strobe-C1-reset) --------------------------------

    #[test]
    fn cb2_strobe_c1_reset_mode() {
        let mut pia = fresh();
        // CRB: CB2 output (bit5=1), strobe mode (bit4=0), C1-reset (bit3=0), IRQ1 enabled, port sel
        pia.write(0x03, 0x04 | 0x20 | 0x01);
        assert!(pia.cb2_output(), "CB2 idles high");

        // Writing port B drives CB2 low (strobe).
        pia.write(0x03, 0x00);
        pia.write(0x02, 0x00); // write DDR (port sel bit=0)
        pia.write(0x03, 0x04 | 0x20 | 0x01); // restore CRB
        let out = pia.write(0x02, 0xab);
        assert_eq!(out.cb2, Some(false), "CB2 goes low on port B write");

        // CB1 active transition doesn't release it — port B read does.
        pia.cb1_w(true);
        pia.cb1_w(false); // set IRQ-B1
        let (_, out) = pia.read(0x02); // clear IRQ-B1 → release CB2
        assert_eq!(out.cb2, Some(true), "CB2 released on port B read");
    }

    // ---- CB2 as output (set/reset mode) ---------------------------------

    #[test]
    fn cb2_set_reset_mode() {
        let mut pia = fresh();
        // CRB: CB2 output (bit5=1), set mode (bit4=1), bit3=1 (set), port sel
        pia.write(0x03, 0x04 | 0x20 | 0x10 | 0x08);
        assert!(pia.cb2_output(), "CB2 set high");

        let out = pia.write(0x03, 0x04 | 0x20 | 0x10); // bit3=0 → clear
        assert_eq!(out.cb2, Some(false));
        assert!(!pia.cb2_output());
    }

    // ---- IRQ lines -------------------------------------------------------

    #[test]
    fn irq_not_asserted_when_disabled() {
        let mut pia = fresh();
        // CRA: IRQ1 disabled (bit0=0), H→L (bit1=0), port selected (bit2=1)
        pia.write(0x01, 0x04);
        pia.ca1_w(true);

        let out = pia.ca1_w(false); // H→L with IRQ disabled
        assert_eq!(out.irq_a, None, "no IRQ when bit0=0");
        assert!(!pia.irq_a_state());
    }

    #[test]
    fn control_register_irq_flags_read_only() {
        let mut pia = fresh();
        pia.write(0x01, 0x04 | 0x01); // IRQ1 enabled

        pia.ca1_w(false); // assert IRQ-A1

        // Writing the control register should not clear IRQ flags (bits 6-7 are R/O).
        pia.write(0x01, 0xff); // attempt to set bits 6-7
        let (ctrl, _) = pia.read(0x01);
        assert_eq!(ctrl & CTL_WRITE_MASK, 0x3f, "only bits 0-5 written");
        // IRQ1 flag should still be set (cleared only by port read).
        assert_ne!(
            ctrl & IRQ1_FLAG,
            0,
            "IRQ1 flag persists after control write"
        );
    }

    // ---- port_b_z_mask --------------------------------------------------

    #[test]
    fn port_b_z_mask_reflects_ddr() {
        let mut pia = fresh();
        pia.write(0x03, 0x00);
        pia.write(0x02, 0b1010_1010); // alternating outputs
        assert_eq!(pia.port_b_z_mask(), 0b0101_0101, "Z mask is inverse of DDR");
    }

    #[test]
    fn ca2_output_mode_ignores_pending_irq2() {
        let mut pia = fresh();
        // CRA: CA2 is input, IRQ2 disabled (bit3=0), active on H->L
        pia.write(0x01, 0x04);

        // Assert CA2 (H->L) -> Sets irq_a2 to true, but IRQ-A is not asserted (since bit3=0)
        let out = pia.ca2_w(false);
        assert_eq!(out.irq_a, None);
        assert!(!pia.irq_a_state());

        // Now configure CA2 as output, manual high mode (bit5=1, bit4=1, bit3=1)
        // Since bit3 is 1 (which would be IRQ2 enable in input mode), we must ensure IRQ-A is NOT asserted.
        let out = pia.write(0x01, 0x04 | 0x20 | 0x10 | 0x08);
        assert_eq!(
            out.irq_a, None,
            "IRQ-A should not assert when CA2 is output mode"
        );
        assert!(!pia.irq_a_state());
    }

    #[test]
    fn cb2_output_mode_ignores_pending_irq2() {
        let mut pia = fresh();
        // CRB: CB2 is input, IRQ2 disabled (bit3=0), active on H->L
        pia.write(0x03, 0x04);
        pia.cb2_w(true); // set initial state to high

        // Assert CB2 (H->L) -> Sets irq_b2 to true, but IRQ-B is not asserted (since bit3=0)
        let out = pia.cb2_w(false);
        assert_eq!(out.irq_b, None);
        assert!(!pia.irq_b_state());

        // Now configure CB2 as output, manual high mode (bit5=1, bit4=1, bit3=1)
        let out = pia.write(0x03, 0x04 | 0x20 | 0x10 | 0x08);
        assert_eq!(
            out.irq_b, None,
            "IRQ-B should not assert when CB2 is output mode"
        );
        assert!(!pia.irq_b_state());
    }
}
