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
- `battery`: open-circuit voltage (OCV) versus state of charge for LiPo, LiHV, Li-ion NMC
  (18650 / 21700) and LiFePO4, terminal voltage `V = OCV(SoC) − I·R0` and the constant-power
  discharge time. Every battery voltage and flight time (Endurance and Multirotor tabs,
  propulsion curves, mission energy, power-system sag, flight-log capacity estimate and the
  simulator) comes from it. See "Battery model" below.
- `winding`: motor winding temperature — copper resistance `R(T) = R20 (1 + 0.00393 (T − 20))`
  and a one-node thermal model (steady state for the propulsion curves, first-order lag with
  a 120 s time constant in the simulator).

`tests/no_duplicate_physics.rs` scans `src/` and fails if a gravity or sea-level density
literal, the AWG diameter formula, the copper resistivity literal or the thrust-to-RPM formula
reappears outside `src/physics/`. Its allowlist is limited to Excel formula text and a few
UI unit conversions and display strings.

## Battery model (new in 0.0.3)

**What changed.** Before 0.0.3 the calculations used the nominal pack energy
(`nominal voltage × capacity × DoD`) at one fixed voltage, and the simulator used a straight
line from 0.88 to 1.14 × nominal (a full pack came out about 14 % above nominal). Now the pack
follows the rested OCV curve of its cell chemistry, and flight times integrate a constant-power
discharge over that curve with the pack resistance (`R0` model, G. L. Plett, *Battery
Management Systems, Vol. I*, Artech House 2015, ch. 2):

- usable energy = `capacity × ∫ OCV(SoC) dSoC` over the top `DoD` of the charge;
- at each state of charge the current is the smaller root of `R0 I² − OCV I + P = 0`, and the
  time is `capacity × ∫ dSoC / I`.

**Curves and sources.** The curves (21 points, SoC 0…1 in 5 % steps, in
`src/physics/battery.rs`) are **representative textbook-level rested curves, not a
measurement of one cell**; they are good to roughly ±30–50 mV in the middle and worse near
empty:

| Chemistry | Window | Shape and source |
| --- | --- | --- |
| LiPo (LiCoO2) | 3.27–4.20 V | Widely published hobby "LiPo resting voltage per state of charge" chart; mid-range shape agrees with the fitted Li-ion polymer OCV of M. Chen, G. A. Rincón-Mora, *IEEE Trans. Energy Conversion* 21(2), 504–511, 2006 |
| LiHV | 3.27–4.35 V | **No published table used**: the LiPo curve stretched to the 4.35 V charge limit (assumption) |
| Li-ion NMC (18650 / 21700) | 3.00–4.18 V | Monotone curve without plateau as reported for NMC/graphite in R. Zhang et al., *Chinese J. Mech. Eng.* 31, 65 (2018) and in low-rate manufacturer discharge curves; measured data: CALCE battery group, University of Maryland |
| LiFePO4 | 2.50–3.45 V | Flat 3.25–3.33 V plateau between 20 % and 85 % with steep ends (Zhang et al. 2018; LFP manufacturer curves) |

The chemistry is read from the cell or pack record's chemistry text (unknown or empty text →
LiPo, the default of new custom cells and packs). The pack resistance is the custom cell's
value when entered, otherwise a 10 % sag of the nominal cell voltage at the cell's continuous
current limit. The power-system tab now uses the same resistance (it used a separate
per-chemistry `K / capacity` estimate before).

**Effect on results.** All six bundled examples use Molicel P42A Li-ion cells (3.6 V
nominal). The rested NMC curve over the top 80 % of the charge averages about 3.85 V, so the
usable energy rises by about 7 %; the pack resistance takes 1–2 % back. Flight times rise by
4–7 %:

| Example | Endurance tab, cruise [min] | Multirotor tab, hover [min] | Propulsion curves, main mode [min] |
| --- | --- | --- | --- |
| fixed_wing_2kg_1600mm | 80.49 → 85.14 (+5.8 %) | — | cruise 69.95 → 74.33 (+6.3 %) |
| flying_wing_1200mm | 81.40 → 86.10 (+5.8 %) | — | cruise 70.62 → 75.05 (+6.3 %) |
| hexa_550_x | — | 26.91 → 28.18 (+4.7 %) | hover 24.39 → 25.95 (+6.4 %) |
| quad_250_x | — | 20.62 → 21.49 (+4.2 %) | hover 19.56 → 20.83 (+6.5 %) |
| quad_275_x | — | 23.70 → 24.77 (+4.5 %) | hover 22.28 → 23.71 (+6.4 %) |
| vtol_quadplane | 75.81 → 80.16 (+5.7 %) | 27.10 → 28.38 (+4.7 %) | cruise 66.51 → 70.68 (+6.3 %) |

**Known limits.** No RC (diffusion) branches, hysteresis, temperature or ageing effects on OCV
and R0, and no Peukert capacity loss. Real cells under load lose some extra voltage to
polarisation that this model does not include, so the delivered energy is an optimistic
estimate by a few percent at high C-rates. The operating points themselves (throttle, current,
static thrust) are still solved at the nominal pack voltage; the end-of-discharge voltage is
shown separately in the power-system tab. Tools that scale a flight time from one power to
another (compute budget, thrust stand what-if, mission energy) use the energy the pack
delivers at the design hover / cruise power.

**Simulator vs calculation.** The simulator's state of charge now counts charge, its
open-circuit voltage is the same curve, and `src/sim/calc_check.rs` measures the flight time
by flying the same condition at four states of charge over the discharge and integrating
`Q dSoC / I` from the simulated current. The sim and calculation flight times now agree within
0.5 % on the examples (tolerance tightened from 10 % to 3 %).

## Motor winding temperature

The propulsion curves already solved the steady winding temperature (loss × thermal
resistance, cooled by airspeed plus propeller wash). The simulator used a fixed 60 °C. It now
carries a temperature per motor that approaches the steady state of the present loss with a
first-order lag, `τ = 120 s`; the winding resistance follows copper's 0.00393 / K. Motors start
at the air temperature on the ground and at the steady cruise / hover temperature in the air.
**The time constant is an assumption** (hobby motor makers publish none; industrial brushless
motors of similar size list winding constants of tens of seconds and whole-motor constants of
several minutes).

## Mission radius with wind

The Endurance and Multirotor tabs show the out-and-back radius in still air (half the
still-air range) and in a steady wind (speed and direction from the outbound track) from the
wind triangle: `R = T (V'² − Wa²) / (2 V')`, `V' = √(V² − Wc²)`, with `Wa` and `Wc` the
along-track and crosswind components (FAA-H-8083-25, ch. 16). A unit test checks that the
radius equals half the range at 0 m/s and the closed forms for head-, tail- and crosswind.
Climb, descent, turns and an extra reserve are not included. For fixed wings the best radius
over all airspeeds is also shown (flying faster into the wind pays).

## Propeller model against UIUC wind-tunnel data

`tests/uiuc_propeller_validation.rs` compares the propeller model (two blades, nominal
diameter and pitch, the default figure of merit 0.65 — **not** tuned) with the UIUC Propeller
Data Site, Volume 1 (J. B. Brandt, M. S. Selig et al., University of Illinois at
Urbana-Champaign; static runs near 5000 rpm and advance-ratio runs near 6000 rpm):

| Propeller | Static CT (UIUC / model) | Static CP (UIUC / model) | Peak η (UIUC / model) | Zero-thrust J (UIUC / model) |
| --- | --- | --- | --- | --- |
| APC 10x4.7SF | 0.124 / 0.100 | 0.050 / 0.039 | 0.650 / 0.604 | 0.658 / 0.470 |
| APC 10x7E | 0.107 / 0.100 | 0.053 / 0.039 | 0.704 / 0.706 | 0.832 / 0.700 |
| APC 9x6E | 0.115 / 0.100 | 0.051 / 0.039 | 0.683 / 0.701 | 0.803 / 0.667 |
| APC 11x4.7SF | 0.119 / 0.100 | 0.046 / 0.039 | 0.647 / 0.578 | ≈0.64 / 0.427 (extrapolated beyond the last measured J = 0.436) |

What this shows:

- **Static thrust coefficient** is 5–19 % low (fixed `CT0 = 0.10`); static power 16–27 % low.
  Use the thrust-stand tab for a measured `Ct`.
- **Peak efficiency** is within 0.07 of the measurements.
- **Efficiency in the working range** (advance ratio up to 85 % of pitch / diameter) is within
  0.05 where measured points exist.
- **Known gap — high advance ratios.** The model puts zero thrust at the nominal pitch /
  diameter, but these APC propellers keep producing thrust up to 1.2–1.5 times that advance
  ratio (most for the slow-flyer series). Near and above `J = pitch / D` the model therefore
  strongly under-predicts thrust and efficiency (e.g. 10x4.7SF at J = 0.46: model η 0.28,
  measured 0.65). Cruise points of a well-matched propeller lie below that range, but a fast
  cruise on a low-pitch propeller will look worse in the model than in reality. The model was
  deliberately not tuned to this data; the test pins the found deviations.

### Independent check on a fifth propeller

The [UIUC static measurements](https://m-selig.ae.illinois.edu/props/volume-1/data/apcsf_9x4.7_static_kt1032.txt)
for the APC 9×4.7 Slow Flyer at 4,942 rpm give CT = 0.1175 and CP = 0.0481.
The unchanged model gives 0.1000 and 0.0388, underestimating these coefficients by
14.9% and 19.3%. The regression test uses the same static tolerances as the first four propellers.

The [6,029 rpm run](https://m-selig.ae.illinois.edu/props/volume-1/data/apcsf_9x4.7_kt1035_6029.txt)
also shows the limit of the approximation. At J = 0.404, measured efficiency was 0.614
and the model gave 0.654. At J = 0.512, measured efficiency was 0.528 and the model
gave 0.241. The test reports all five sampled deviations. Passing the static check
does not establish accuracy across the forward-flight envelope.

Run `cargo test --locked --test uiuc_propeller_validation -- --nocapture` to see the comparison.

### External flight log import

The following public fixtures exercise binary decoding independently of the aerodynamic model.
Keep the files outside the repository. Use the linked revisions and verify each SHA-256 digest.

| File | Expected import | SHA-256 |
| --- | --- | --- |
| [sample.ulg](https://raw.githubusercontent.com/PX4/pyulog/07efc5ba91eea280fa48b6f8a061c9512c7b5c2b/test/sample.ulg) | No battery samples. The importer returns NoSamples. | `81952e6059bc095717e7911c010e07f85749d6b04d332a5ffc51575a3fd0a558` |
| [sample.bin](https://raw.githubusercontent.com/ArduPilot/MethodicConfigurator/8685723c819d4439e686eb0943187f5e2baa54a8/ardupilot_methodic_configurator/vehicle_templates/ArduCopter/Tarot_X4/2024-08-05%2018-48-54.bin) | 1,419 samples over 141.8 s. The last incomplete message triggers a warning. | `a4dc00507cc8448c0ce320279e70040de3af3439dd4c3dd5363a7fa388609108` |
| [sample_log_small.ulg](https://raw.githubusercontent.com/PX4/pyulog/07efc5ba91eea280fa48b6f8a061c9512c7b5c2b/test/sample_log_small.ulg) | 21 samples from the first battery over 6.0 s. The two batteries stay separate. | `68d1020f688109f027dba08d2950247cc0ae34aaefdcf37e4a7d60838f3e1aa3` |

Set `WERSEUS_LOG_DIR` to the directory containing the three files and run
`cargo test --locked --test external_logs -- --ignored --nocapture`.
The two PX4 fixtures come from pyulog. The DataFlash recording comes from the
ArduPilot MethodicConfigurator Tarot X4 template. These checks cover file handling.
They do not measure prediction error for an aircraft.

## Control-surface effectiveness

The AVL export now writes `CONTROL` blocks for the project's control surfaces (aileron,
elevator, rudder, elevon = elevator + aileron, ruddervator = elevator + rudder, flap), with
extra sections at each surface's span ends and the hinge at `1 − chord ratio`. The control
tuning tab shows the steady roll helix angle `pb/2V` and roll rate at full aileron (strip
theory, R. C. Nelson, *Flight Stability and Automatic Control*, ch. 5) and the elevator pitch
control power `Cm_δe` (tail volume × thin-airfoil flap effectiveness). The flap effectiveness
is the ideal thin-airfoil value, so both are upper estimates; tip losses and aileron reversal
are not modelled. The bundled examples give pb/2V ≈ 0.18 (fixed wing, VTOL) and ≈ 0.34
(flying wing, wide default elevons).

## What is verified by automated tests

| Check | Where | Meaning |
| --- | --- | --- |
| ISA density and temperature at 500 m against published ISA table values (1.16727 kg/m³, 284.90 K), 0.1 % | `tests/reference_aircraft.rs` | Atmosphere model matches ISO 2533 |
| Quadcopter hover: weight, thrust per motor, induced velocity, ideal / electric power, endurance and hover RPM against closed-form momentum theory (endurance: constant-power discharge of the `R0` battery model on the LiPo OCV curve, integrated independently in the test), 0.1 % | `tests/reference_aircraft.rs` | The pipeline implements the textbook equations (Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Ch. 2) |
| Coaxial power ratio for a user-set interference factor, 0.1 % | `tests/reference_aircraft.rs` | The formula is applied correctly; the factor itself is an input |
| Fixed-wing stall speed, induced-drag factor, cruise L/D, electric range with hotel load (battery energy from the `R0` model on the NMC OCV curve), static ideal power against closed-form relations, 0.1 % | `tests/reference_aircraft.rs` | Internal consistency with Anderson / Raymer / Traub-style relations |
| VTOL hover and cruise consistency, 0.1 % | `tests/reference_aircraft.rs` | The two modes share consistent weight and power relations |
| Every tab uses the same RPM, induced-velocity and AWG results | `src/physics/mod.rs` and the unit tests in each module | A change to a shared formula reaches all tabs |

The reference cases are analytic: the expected values are computed from the textbook
equations in the test, not taken from measurements of a specific real aircraft. No
manufacturer or flight-test data is used in these cases.

## What is not verified

These are known limits of the models, not measured error bars. No comparison against flight
or bench measurements has been run for them.

- **Static thrust coefficient.** Hover RPM uses a fixed `Ct = 0.10`. The UIUC comparison
  above shows APC propellers at 0.107–0.124, so RPM estimates are a few percent high unless a
  measured `Ct` (thrust stand tab) is used.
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
