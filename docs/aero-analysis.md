# From your XFLR5 model to a flight model

The simulator flies the v1 aircraft (`sim/jsbsim/aircraft/v1plane`): the
build plan's geometry, mass and gear, with *estimated* aerodynamics (lift
slope, drag, stability and control derivatives typical of an aspect-ratio-14
tapered wing). To make it behave like *your* plane, and to tune the autopilot
against it, we need its real aerodynamics. XFLR5 itself is a desktop program, but
the same kind of analysis runs in Python with **AeroSandbox**:

* vortex-lattice and aero build-up methods, the same family of methods as
  XFLR5's VLM / panel analyses;
* **NeuralFoil**, a model trained on XFOIL results (XFLR5 uses XFOIL
  internally), for airfoil polars including stall.

So XFLR5 is not needed to run the analyses. It is only needed to get the
geometry out.

## What to export from XFLR5

Any of these work. More is better.

1. **Airfoils**: in the airfoil (Direct Foil Design) module, *File → Export
   foil* to a `.dat` file for each airfoil used (wing, tail).
2. **The plane**: in the Plane module, *Plane → Export to XML*, or
   *Export to AVL*. The `.xfl` project file itself is useful too.
3. **Mass and balance**: total mass, and the balance point (CG) measured from
   the nose or from the wing leading edge. XFLR5's *Inertia* tab has this if
   you filled it in; otherwise a measurement on the real parts is better.
4. **Fuselage** length and width, if it is not in the model.
5. Any **analysis results** you already have (*export polars*, stability
   analysis results). These are used to cross-check.

Screenshots of the XFLR5 wing/tail dialogs are fine if exporting is awkward.

## What comes out

From the geometry and mass:

* lift, drag and pitching moment vs. angle of attack, the stall angle and
  stall speed
* neutral point, **static margin** (how stable it is in pitch), and the
  trim speed and angle at your CG
* lateral/directional stability (dihedral effect, weathercock stability) and
  damping
* **control-surface sizing**: a proposal for aileron, elevator and rudder
  size and travel (°), checked for roll rate, pitch authority at the flare,
  and crosswind capability. Typical starting points are: ailerons 20–25 % of
  chord over the outer 40–50 % of each half-span; elevator 30–40 % of the
  tail chord; rudder 30–40 %; ±20–25° travel. The analysis then refines
  these numbers.
* **motor and propeller requirement**: the thrust needed at take-off, climb
  and cruise for your mass and drag, turned into a shopping spec (thrust in
  grams, a typical motor size, Kv range and prop size). Several candidate
  combinations are then flown in the simulator.
* a **JSBSim aircraft file** generated from the coefficients. The autopilot
  is re-tuned against it and `sim/regression.py` (36 scenarios) is re-run.

The steps will be scripted (`sim/aero/`) so you can re-run them yourself
after a design change: edit the geometry file, run one command, get the new
coefficients, JSBSim model and regression result.

## Limits worth knowing

* Vortex-lattice methods are accurate for small angles and attached flow.
  Stall, post-stall, the propeller's slipstream and the fuselage are
  approximations. That is fine for tuning, but the first flights still need
  margin (fly faster than the predicted stall speed and use gentle bank
  angles).
* 3D-printed surfaces are rougher than CAD shows, which raises drag and can
  lower maximum lift. Expect to correct the model after the first flights;
  the telemetry logs (`ground/logs`) are what we compare against.
* The safety of a first flight comes from the staged plan in
  [flight-test-plan.md](flight-test-plan.md) (hand-flown from the ground
  station, close in, before anything autonomous), not from the model alone.
