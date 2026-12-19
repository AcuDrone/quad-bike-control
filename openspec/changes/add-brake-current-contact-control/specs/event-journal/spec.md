## ADDED Requirements
### Requirement: Brake Journal Events
The journal SHALL record the current-sense mux expander faults and the first time-bounded
retraction of a boot (stage 1, firmware 1.6.10) and, from stage 2, the brake events that tell the
operator the brake left current-based control, lost its zero point, ran into the heat cap, or
learned / lost its contact point. A time-bounded retraction SHALL never be a warning by itself,
because the quad's In5 sensor is broken and the bound ends every release in stage 1.

Brake events SHALL use a new source `BRAKE`, introduced in stage 1. It SHALL be added to `JSrc` after `RTC` and before
`COUNT`, the same position it has on the `aztec` branch, so the two branches keep one numbering.
The existing deduplication rules SHALL apply.

#### Scenario: Mux expander fault and recovery
- **WHEN** a write or read-back of the current-sense mux expander U2 fails
- **THEN** `I2C W ismux_fail addr=0x1C err=<code>` SHALL be journaled
- **AND** `I2C I ismux_ok` SHALL be journaled when it is configured again

#### Scenario: Fallback entry and end
- **WHEN** the brake enters the time-based fallback
- **THEN** `BRAKE W fallback reason=<is_fault|bad_base|no_rise|no_retract> base_mv=<n> ms=<ms>`
  SHALL be journaled once per entry
- **AND** `BRAKE I fallback_end` SHALL be journaled when an `is_fault` fallback ends

#### Scenario: Time-bounded retraction (stage 1)
- **WHEN** in firmware 1.6.10 a retraction is ended by the retract time bound without In5
  asserting
- **THEN** `BRAKE I retract_bound ms=<n>` SHALL be journaled the first time in a boot only, and
  never as a warning

#### Scenario: Retract timeout (stage 2)
- **WHEN** from firmware 1.6.11 retract current was seen during a retreat but never collapsed
  before the bound
- **THEN** `BRAKE W retract_timeout ms=<n>` SHALL be journaled
- **AND** a retreat that ends by the bound with no retract current seen SHALL NOT journal
  `retract_timeout` (it is either silent or the fallback `no_retract`)

#### Scenario: Heat cap
- **WHEN** the heat cap reduces the brake PWM
- **THEN** `BRAKE I heat_cap pwm=<before> ms=<held>` SHALL be journaled

#### Scenario: Boot contact probe
- **WHEN** the boot contact probe runs, is skipped, fails or is aborted
- **THEN** `BRAKE I probe ms=<C> base_mv=<n>`, `BRAKE I probe_skip reason=<condition>` or
  `BRAKE W probe_fail reason=<no_rise|bad_base|no_zero|aborted>` SHALL be journaled, at most once per boot

#### Scenario: Learned contact invalidated
- **WHEN** the learned contact time is cleared
- **THEN** `BRAKE W contact_invalid reason=<jump|fallback|retract_timeout|early>`
  SHALL be journaled

#### Scenario: Routine contacts are not journaled
- **WHEN** a normal contact is detected during a brake application or the learned time is updated
  within its tolerance
- **THEN** it SHALL be logged on the console only, not journaled
