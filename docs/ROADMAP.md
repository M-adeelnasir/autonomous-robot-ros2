# Roadmap

Status vocabulary: **Not started**, **In progress**, **Implemented**,
**Tested and validated**. Validation claims apply only to the stated scope.
Learner review is tracked separately.

## Phase 1 — foundation and simulation

Overall status: **In progress**.

| Milestone | Deliverable | Engineering status | Learner review |
|---|---|---|---|
| 1.1 Foundation | Git, empty workspace, requirements and project records | Tested and validated (repository checks only) | Pending |
| 1.2 Integration proof | ROS starts Windows Webots and connects a controller | Tested and validated (connection and bounded cleanup) | Pending |
| 1.3 Robot model | Checked dimensions, devices, frames and wheel directions | Not started | Not started |
| 1.4 Warehouse baseline | Simple warehouse and repeatable starting conditions | Not started | Not started |
| 1.5 Motion validation | Measured translation, rotation, stopping and restart | Not started | Not started |

### Milestone 1.1 review gate

- [x] Repository checks recorded in TESTING.md.
- [ ] Adeel reviews the structure, scenario and responsibility boundaries.
- [ ] Adeel completes the data-flow exercise in LEARNING_LOG.md.
- [x] Adeel confirms readiness for 1.2 (explicitly requested on 2026-12-17).

### Milestone 1.2 review gate

- [x] Two packages build; eight tests and configured lint checks pass.
- [x] Two final live runs show progressing heartbeat and clock with single owners.
- [x] A stopped fixture fails the bounded check; no active fixture driver remains.
- [x] Forced upstream-controller cleanup is recorded as a known limitation.
- [ ] Adeel performs and explains the pause/resume exercise.
- [ ] Adeel confirms readiness for 1.3.

The earlier 1.1 exercise answers remain unrecorded. Adeel explicitly authorized
1.2; this is permission to proceed, not evidence of conceptual mastery.

### Proposed Phase 1 acceptance criteria

These are targets, not measured achievements:

- Five consecutive successful launches using the documented procedure.
- Stationary startup and orderly shutdown without orphaned project processes.
- Forward, reverse and rotation commands have verified signs.
- Consistent simulation timestamps and fixed sensor transforms.
- Zero motor commands within a proposed 0.5 s of command-stream loss while
  simulation advances; choose and document the freshness clock before coding.
- Three repeats each of a 2 m straight run and a 90° turn.
- Initial target endpoint errors: ≤0.10 m and ≤5°, subject to geometry review.
- Record real-time factor, CPU and memory before judging performance.

## Later phases

| Phase | Scope | Status |
|---|---|---|
| 2 | Sensors, differential-drive motion, odometry and TF2 | Not started |
| 3 | State estimation, educational filters and sensor fusion | Not started |
| 4 | Occupancy mapping, SLAM and known-map localization | Not started |
| 5 | Educational planning/tracking and Nav2 integration | Not started |
| 6 | Dynamic obstacles, recovery and simulated fault handling | Not started |
| 7 | Pickup/delivery mission management | Not started |
| 8 | Monitoring backend and dashboard | Not started |
| 9 | Expanded reproducible benchmarks and CI/CD | Not started |
| 10–12 | Research extensions: RL, fleet coordination, physical robot | Not started; future extensions |

Testing and reproducible experiments begin with the first implemented component;
they are not postponed until Phase 9.

The first functional mission MVP targets ≥19/20 successful static-scenario
missions, zero recorded collisions, and station arrival within 0.15 m and 10°.
It also requires acknowledgement, cancellation and explicit mission results.
Freeze the scenario and measurement definitions before evaluating these targets.
