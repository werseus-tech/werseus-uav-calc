# Calculation accuracy and validation

This page states what the calculator's physics is checked against, and what it is not.
WerSeuS – UAV Calc is a conceptual-design tool: it is meant for sizing and comparing designs,
not for certification or final performance guarantees.

## Shared physics module

Constants and formulas used by more than one analysis tab live in `src/physics/`:

- `constants`: `G0 = 9.80665 m/s²` (ISO 80000-3), `RHO0 = 1.225 kg/m³` (ISA sea level),
  `NU0` (ISA sea-level kinematic viscosity) and `CT_DEFAULT = 0.10` (static thrust coefficient).
- `rotor`: propeller speed from static thrust (`T = Ct · rho · n² · D⁴`) and ideal motor
  speed from `Kv · V`.
- `momentum`: actuator-disk (momentum theory) induced velocity and ideal power, in hover,
  axial flight and forward flight.
- `wire`: copper AWG geometry, resistance at temperature, ampacity and mass per metre.

`tests/no_duplicate_physics.rs` scans `src/` and fails if a gravity or sea-level density
literal, the AWG diameter formula, the copper resistivity literal or the thrust-to-RPM formula
reappears outside `src/physics/`. Its allowlist is limited to Excel formula text and a few
UI unit conversions and display strings.

## What is verified by automated tests

| Check | Where | Meaning |
| --- | --- | --- |
| ISA density and temperature at 500 m against published ISA table values (1.16727 kg/m³, 284.90 K), 0.1 % | `tests/reference_aircraft.rs` | Atmosphere model matches ISO 2533 |
| Quadcopter hover: weight, thrust per motor, induced velocity, ideal / electric power, endurance and hover RPM against closed-form momentum theory, 0.1 % | `tests/reference_aircraft.rs` | The pipeline implements the textbook equations (Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Ch. 2) |
| Coaxial power ratio for a user-set interference factor, 0.1 % | `tests/reference_aircraft.rs` | The formula is applied correctly; the factor itself is an input |
| Fixed-wing stall speed, induced-drag factor, cruise L/D, electric range with hotel load, static ideal power against closed-form relations, 0.1 % | `tests/reference_aircraft.rs` | Internal consistency with Anderson / Raymer / Traub-style relations |
| VTOL hover and cruise consistency, 0.1 % | `tests/reference_aircraft.rs` | The two modes share consistent weight and power relations |
| Every tab uses the same RPM, induced-velocity and AWG results | `src/physics/mod.rs` and the unit tests in each module | A change to a shared formula reaches all tabs |

The reference cases are analytic: the expected values are computed from the textbook
equations in the test, not taken from measurements of a specific real aircraft. No
manufacturer or flight-test data is used in these cases.

## What is not verified

These are known limits of the models, not measured error bars. No comparison against flight
or bench measurements has been run for them.

- **Static thrust coefficient.** Hover RPM uses a fixed `Ct = 0.10`. Real propellers differ,
  so RPM estimates can be off by a noticeable margin unless a measured `Ct` (thrust stand
  tab) is used.
- **Figure of merit and efficiencies.** Electric power depends directly on the figure of
  merit and motor / ESC efficiencies entered by the user.
- **Aerodynamics.** Zero-lift drag comes from a conceptual skin-friction build-up with a
  parabolic polar. It does not model separation or detailed interference drag.
- **Forward-flight multirotor power.** Uses momentum-theory induced velocity plus estimated
  parasitic and profile power; the flat-plate area and profile power ratio are estimates.
- **Structures.** Beam models are classical idealisations, not 3D finite-element analyses.
- **Wire temperature.** Natural and forced convection correlations are textbook
  correlations for ideal cylinders.
- **Acoustics, radar and infrared signature.** These are scaling-based comparison tools, not
  calibrated predictions.

For decisions that matter, confirm results with bench tests and flight tests.

## Constants note

The shared gravity constant is the standard value 9.80665 m/s². Earlier versions used 9.81 in
a few places (wire thermal convection, an explanatory text); those now use the standard value,
which changes affected results by about 0.03 %.
