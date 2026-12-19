# Learning log

A topic being documented or present in an earlier project does not establish
mastery. Adeel's answers, implementation and analysis provide learning evidence.

| Topic | Introduced in AutoNav | Practiced here | Implemented independently here | Further study / evidence |
|---|---|---|---|---|
| Layered architecture and adapter boundary | Written introduction | Pending review | Not yet | Data-flow exercise below |
| Commands, measurements and ground truth | Written introduction | Pending review | Not yet | Explain why these differ |
| Colcon underlay/overlay isolation | Written introduction | Not yet | Not yet | Explain why old overlays stay unsourced |
| Differential-drive equations | Discussed in planning | Not yet | Not yet | Confirm geometry and wheel signs in 1.3 |
| TF frames and transform ownership | Written proposal | Not yet | Not yet | Inspect actual TF when implemented |
| Simulation time and command freshness | Written proposal | Not yet | Not yet | Choose clocks against failure cases |

## Milestone 1.1 — architecture exercise

### Theory and intuition

A command expresses desired motion. A measurement describes what a sensor
observed. Ground truth describes the simulator's underlying state.

A simulator adapter translates device APIs into the robot's agreed interfaces.
A reusable algorithm should operate on ordinary numerical data or documented
robotics interfaces without requiring a Webots device object.

Keeping these boundaries explicit lets us replace simulation with hardware and
evaluate estimation errors without giving the estimator privileged information.

### Practical task — owned by Adeel

Reply in chat or add your answers below; no code is required yet.

1. Draw or describe the path of a velocity command from its ROS publisher to
   the two wheel motors. Where does conversion from m/s to rad/s belong?
2. Describe the separate return paths for a wheel encoder measurement and
   simulator ground truth. Which one may inform odometry, and why?
3. If commands stop arriving while Webots is running, which component can
   directly enforce zero wheel commands? What future independent monitoring
   would add protection?
4. Which data processing could remain unchanged if a physical wheel driver
   replaced Webots?

### Review and analysis

We will review the answers against ARCHITECTURE.md and identify unclear
boundaries before milestone 1.2. There is no independently implemented AutoNav
algorithm or demonstrated conceptual mastery recorded yet.

**Adeel's answers:** Pending.

**Review notes:** Pending.

## Next meaningful implementation exercise

During the robot-model milestone, derive and implement a small wheel-velocity
conversion, verify straight and turning cases, and explain the effects of wrong
wheel radius, wrong wheel separation and reversed motor signs.

## Milestone 1.2 — integration and lifecycle

Adeel explicitly requested this milestone; earlier exercise answers remain
pending. The written introduction and implementation now cover:

- External controllers: matching simulator host, port and robot name.
- One physics step owner, one /clock publisher and step-driven heartbeats.
- Simulation timestamps versus monotonic wall-time health-check deadlines.
- DNS tunneling versus Windows host addressing in WSL.
- Why a stopped wrapper or released TCP port does not prove its driver exited.
- Process ownership, bounded cleanup and the remaining graceful-shutdown limit.

**Introduced:** the concepts above and the milestone guide.
**Practiced by Adeel:** not yet recorded.
**Implemented independently by Adeel:** not yet recorded.
**Further study:** pause/resume behaviour, graph presence versus data progress,
and why a heartbeat is insufficient evidence of correct robot movement.

Complete the practical task in MILESTONE_1_2.md and add your observations here.
Explain why heartbeat stamps differ by 1.024 s with a 32 ms step and a nominal
1 s publication period. Your answers remain learner-owned.

## Viewpoint troubleshooting — 2026-12-19

Adeel reported a passing bridge check with a blank viewport. The cause was a
camera position without a matching viewing orientation. A top-down orientation
fixed the image and was checked independently of ROS topic health.
Concept introduced: operational telemetry and visual presentation need separate
validation. Independent implementation/understanding is not yet recorded.
