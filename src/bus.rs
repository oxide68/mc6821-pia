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

use mc68xx_bus::BusDevice;
use mc68xx_bus::BusSignals;

use crate::Pia6821;

/// Thin [`BusDevice`] adapter that wires a [`Pia6821`] into an [`mc68xx_bus::MemoryMap`].
///
/// Maps `IRQA` and `IRQB` to arbitrary [`BusSignals`] (for example, both to
/// `BusSignals::IRQ`, or `IRQA` to `BusSignals::IRQ` and `IRQB` to `BusSignals::FIRQ`).
///
/// This adapter uses an instruction-level timing model: `tick()` samples the
/// current `IRQA`/`IRQB` levels, and [`Outputs`](crate::Outputs) from CPU
/// `read`/`write` calls (including `CA2`/`CB2` strobe events) are discarded.
/// Boards that need immediate reactions to port writes or `CA2`/`CB2` strobes
/// should wrap [`Pia6821`] directly in their own [`BusDevice`] implementation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PiaDevice {
    pia: Pia6821,
    irq_a_signal: BusSignals,
    irq_b_signal: BusSignals,
}

impl PiaDevice {
    /// Creates a new `PiaDevice` with configurable CPU interrupt routing.
    #[allow(clippy::similar_names)]
    #[must_use]
    pub const fn new(irq_a_signal: BusSignals, irq_b_signal: BusSignals) -> Self {
        Self {
            pia: Pia6821::new(),
            irq_a_signal,
            irq_b_signal,
        }
    }

    /// Creates a new `PiaDevice` with both `IRQA` and `IRQB` wired to `BusSignals::IRQ`.
    #[must_use]
    pub const fn with_irq() -> Self {
        Self::new(BusSignals::IRQ, BusSignals::IRQ)
    }

    /// Wraps an existing [`Pia6821`] with the given interrupt routing.
    #[allow(clippy::similar_names)]
    #[must_use]
    pub const fn from_pia(
        pia: Pia6821,
        irq_a_signal: BusSignals,
        irq_b_signal: BusSignals,
    ) -> Self {
        Self {
            pia,
            irq_a_signal,
            irq_b_signal,
        }
    }

    /// Returns a shared reference to the underlying [`Pia6821`].
    #[inline]
    #[must_use]
    pub const fn pia(&self) -> &Pia6821 {
        &self.pia
    }

    /// Returns a mutable reference to the underlying [`Pia6821`].
    #[inline]
    #[must_use]
    pub const fn pia_mut(&mut self) -> &mut Pia6821 {
        &mut self.pia
    }

    /// Consumes the adapter and returns the underlying [`Pia6821`].
    #[inline]
    #[must_use]
    pub const fn into_inner(self) -> Pia6821 {
        self.pia
    }
}

impl Default for PiaDevice {
    fn default() -> Self {
        Self::with_irq()
    }
}

impl BusDevice for PiaDevice {
    fn read(&mut self, offset: u16) -> u8 {
        self.pia.read((offset & 0x03) as u8).0
    }

    fn peek(&self, offset: u16) -> u8 {
        self.pia.peek((offset & 0x03) as u8)
    }

    fn write(&mut self, offset: u16, value: u8) {
        let _ = self.pia.write((offset & 0x03) as u8, value);
    }

    fn reset(&mut self) {
        let _ = self.pia.reset();
    }

    fn participates_in_tick(&self) -> bool {
        !self.irq_a_signal.is_empty() || !self.irq_b_signal.is_empty()
    }

    fn tick(&mut self, _cycles: u64) -> BusSignals {
        let mut signals = BusSignals::EMPTY;
        if self.pia.irq_a() {
            signals |= self.irq_a_signal;
        }
        if self.pia.irq_b() {
            signals |= self.irq_b_signal;
        }
        signals
    }
}

#[cfg(test)]
mod tests {
    use mc68xx_bus::BusSignals;
    use mc68xx_bus::MemoryMapBuilder;

    use super::PiaDevice;

    #[test]
    fn memory_map_integration_routes_irqs_and_peeks_without_side_effects() {
        let mut builder = MemoryMapBuilder::new();
        let pia_id = builder
            .device(
                0x8000..=0x8003,
                PiaDevice::new(BusSignals::IRQ, BusSignals::FIRQ),
            )
            .unwrap();
        let mut bus = builder.build();

        // Enable IRQA1 (falling CA1) and IRQB1 (falling CB1), select data registers.
        bus.write(0x8001, 0x05);
        bus.write(0x8003, 0x05);
        assert_eq!(bus.tick_devices(0), BusSignals::EMPTY);

        // Trigger CA1 -> IRQ, CB1 -> FIRQ.
        let _ = bus.device_mut(pia_id).pia_mut().set_ca1(false);
        assert_eq!(bus.tick_devices(0), BusSignals::IRQ);
        let _ = bus.device_mut(pia_id).pia_mut().set_cb1(false);
        assert_eq!(bus.tick_devices(0), BusSignals::IRQ | BusSignals::FIRQ);

        // Peek PRA/PRB must not clear either interrupt.
        let _ = bus.peek(0x8000);
        let _ = bus.peek(0x8002);
        assert_eq!(bus.tick_devices(0), BusSignals::IRQ | BusSignals::FIRQ);

        // Reading PRA clears only IRQA; reading PRB clears IRQB.
        let _ = bus.read(0x8000);
        assert_eq!(bus.tick_devices(0), BusSignals::FIRQ);
        let _ = bus.read(0x8002);
        assert_eq!(bus.tick_devices(0), BusSignals::EMPTY);

        // Board reset clears PIA registers.
        bus.reset();
        assert_eq!(bus.peek(0x8001), 0x00);
        assert_eq!(bus.peek(0x8003), 0x00);
    }

    #[test]
    fn constructors_empty_irq_routing_and_mirrored_offsets() {
        use mc68xx_bus::BusDevice;

        use crate::Pia6821;

        // Empty interrupt routing opts out of tick participation.
        let unrouted = PiaDevice::new(BusSignals::EMPTY, BusSignals::EMPTY);
        assert!(!unrouted.participates_in_tick());

        // Default routes both IRQA and IRQB to BusSignals::IRQ.
        let mut dev = PiaDevice::default();
        assert!(dev.participates_in_tick());
        assert_eq!(dev, PiaDevice::with_irq());

        // High offsets mirror onto RS1:RS0 cleanly.
        dev.write(0x0105, 0x05); // CRA mirror
        assert_eq!(dev.peek(0x0101), 0x05);
        let _ = dev.pia_mut().set_ca1(false);
        assert_eq!(dev.tick(0), BusSignals::IRQ);
        let _ = dev.read(0x0104); // PRA mirror clears IRQA
        assert_eq!(dev.tick(0), BusSignals::EMPTY);

        // Wrapping and unwrapping preserves PIA state.
        let mut pia = Pia6821::new();
        let _ = pia.write(0, 0xF0);
        let wrapped = PiaDevice::from_pia(pia.clone(), BusSignals::NMI, BusSignals::EMPTY);
        assert!(wrapped.participates_in_tick());
        assert_eq!(wrapped.pia(), &pia);
        assert_eq!(wrapped.into_inner(), pia);
    }
}
