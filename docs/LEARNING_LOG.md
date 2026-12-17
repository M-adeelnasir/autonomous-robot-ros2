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
