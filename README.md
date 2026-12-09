# Iron Curtain — Minimal `no_std` Typestate Safety Gate

A sanitized reference pattern demonstrating compile-time state-machine enforcement for safety-critical autonomous control loops (`#![no_std]`, `#![forbid(unsafe_code)]`, zero heap allocation).

## Core Pattern
- **Unreachable Illegal States:** `SafetyGate<Unarmed>` and `SafetyGate<Faulted>` do not implement `.dispatch()`. Attempting to issue actuator commands prior to arming or after a fault trip fails at compile time.
- **Deterministic Fault Latching:** Any invariant violation (`Undervoltage`, `WatchdogTimeout`, `CommandOutOfBounds`) consumes `SafetyGate<Armed>` and returns `SafetyGate<Faulted>`, forcing an explicit `reset()` cycle before re-arming.

## Verify
```bash
cargo test