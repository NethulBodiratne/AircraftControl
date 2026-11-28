# ⚠️ OBSOLETE — rough draft (archived)

This branch preserves the **first rough-draft version** of AircraftControl
(Arduino sketch + Raspberry Pi Sense HAT experiments) exactly as it was on
`main` at commit `328adbf` (Jan 8, 2026).

It is **not maintained and should not be flown**. Known problems include
non-returning sensor getters, an altitude PID whose derivative term never
updates, an inverted roll-rate damping sign, inconsistent elevator sign
conventions, and a low-battery fault that cuts the motor in flight.

The current, rewritten project lives on the `main` branch.
