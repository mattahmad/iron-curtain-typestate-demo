#![no_std]
#![forbid(unsafe_code)]

use core::marker::PhantomData;

/// Typestate markers enforcing valid actuator lifecycle states at compile time.
#[derive(Debug)]
pub struct Unarmed;
#[derive(Debug)]
pub struct Armed;
#[derive(Debug)]
pub struct Faulted;

/// Hardware actuator commands permitted only when the gate is in the `Armed` state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActuatorCommand {
    pub throttle_pct: u8,
}

/// Telemetry bounds checked before every transition or dispatch.
#[derive(Debug, Clone, Copy)]
pub struct TelemetrySnapshot {
    pub bus_voltage_mv: u16,
    pub watchdog_ok: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyFault {
    Undervoltage,
    WatchdogTimeout,
    CommandOutOfBounds,
}

/// Zero-allocation deterministic safety gate using PhantomData typestates.
#[derive(Debug)]
pub struct SafetyGate<State> {
    min_voltage_mv: u16,
    max_throttle_pct: u8,
    _state: PhantomData<State>,
}

impl SafetyGate<Unarmed> {
    pub const fn new(min_voltage_mv: u16, max_throttle_pct: u8) -> Self {
        Self {
            min_voltage_mv,
            max_throttle_pct,
            _state: PhantomData,
        }
    }

    /// Transitions from `Unarmed` to `Armed` only if pre-arm safety invariants hold.
    pub fn arm(self, telemetry: TelemetrySnapshot) -> Result<SafetyGate<Armed>, (SafetyGate<Faulted>, SafetyFault)> {
        if !telemetry.watchdog_ok {
            return Err((self.into_faulted(), SafetyFault::WatchdogTimeout));
        }
        if telemetry.bus_voltage_mv < self.min_voltage_mv {
            return Err((self.into_faulted(), SafetyFault::Undervoltage));
        }
        Ok(SafetyGate {
            min_voltage_mv: self.min_voltage_mv,
            max_throttle_pct: self.max_throttle_pct,
            _state: PhantomData,
        })
    }

    const fn into_faulted(self) -> SafetyGate<Faulted> {
        SafetyGate {
            min_voltage_mv: self.min_voltage_mv,
            max_throttle_pct: self.max_throttle_pct,
            _state: PhantomData,
        }
    }
}

impl SafetyGate<Armed> {
    /// Dispatches a bounded command. Consumes `self` on fault, making post-fault
    /// command dispatch a compile-time impossibility.
    pub fn dispatch(
        self,
        cmd: ActuatorCommand,
        telemetry: TelemetrySnapshot,
    ) -> Result<(Self, ActuatorCommand), (SafetyGate<Faulted>, SafetyFault)> {
        if !telemetry.watchdog_ok {
            return Err((self.trip(), SafetyFault::WatchdogTimeout));
        }
        if telemetry.bus_voltage_mv < self.min_voltage_mv {
            return Err((self.trip(), SafetyFault::Undervoltage));
        }
        if cmd.throttle_pct > self.max_throttle_pct {
            return Err((self.trip(), SafetyFault::CommandOutOfBounds));
        }
        Ok((self, cmd))
    }

    /// Explicit operator disarm back to `Unarmed`.
    pub fn disarm(self) -> SafetyGate<Unarmed> {
        SafetyGate {
            min_voltage_mv: self.min_voltage_mv,
            max_throttle_pct: self.max_throttle_pct,
            _state: PhantomData,
        }
    }

    const fn trip(self) -> SafetyGate<Faulted> {
        SafetyGate {
            min_voltage_mv: self.min_voltage_mv,
            max_throttle_pct: self.max_throttle_pct,
            _state: PhantomData,
        }
    }
}

impl SafetyGate<Faulted> {
    /// Explicit fault recovery path back to `Unarmed` once hardware interlocks clear.
    pub fn reset(self, telemetry: TelemetrySnapshot) -> Result<SafetyGate<Unarmed>, Self> {
        if telemetry.watchdog_ok && telemetry.bus_voltage_mv >= self.min_voltage_mv {
            Ok(SafetyGate {
                min_voltage_mv: self.min_voltage_mv,
                max_throttle_pct: self.max_throttle_pct,
                _state: PhantomData,
            })
        } else {
            Err(self)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enforces_valid_arm_dispatch_and_fault_latch() {
        let gate = SafetyGate::new(22_000, 80);
        let nominal = TelemetrySnapshot { bus_voltage_mv: 24_000, watchdog_ok: true };

        let armed = gate.arm(nominal).expect("nominal telemetry should arm");
        let (armed, applied) = armed
            .dispatch(ActuatorCommand { throttle_pct: 50 }, nominal)
            .expect("in-bounds command should pass");
        assert_eq!(applied.throttle_pct, 50);

        // Out-of-bounds command trips gate into `SafetyGate<Faulted>`
        let err = armed
            .dispatch(ActuatorCommand { throttle_pct: 95 }, nominal)
            .expect_err("overspeed command must trip gate");
        assert_eq!(err.1, SafetyFault::CommandOutOfBounds);

        // `err.0` is now `SafetyGate<Faulted>` — `.dispatch()` does not exist on this type.
        let _recovered: SafetyGate<Unarmed> = err.0.reset(nominal).expect("should reset on nominal");
    }
}