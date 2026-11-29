# COMP0216 Inverted Pendulum Cart

A self-balancing inverted pendulum on a cart: designed, modelled, simulated and built for UCL's COMP0216 *Systems Engineering for Real-time Systems* module (Team 1: Yash Joshi, Han Se Kendall, Edwin Redhead, Aryan Rishi, March 2026).

The project covers system modelling, controller design (LQR, LQI, PID, MPC and pole placement), state estimation (Kalman filters), CasADi code generation for an ESP32, and the custom cart's electronics and mechanical build.

<p align="center">
  <img src="media/report/fig50-complete-mechanical-assembly.jpg" alt="Complete mechanical assembly of the cart" width="720">
</p>

## Videos

The clips below are short GIF excerpts. Click any of them to watch the full video on YouTube.

| [Video 1: Simulation and real-world results](https://youtu.be/g8Z_5CpKOOY) | [Video 2: Design and project planning](https://youtu.be/_w6RA95qtTo) |
|:---:|:---:|
| [<img src="media/video/hardware_disturbance_rejection.gif" alt="Cart balancing the pendulum through disturbances" width="400">](https://youtu.be/g8Z_5CpKOOY?t=91) <br> Hardware disturbance rejection | [<img src="media/video/mechanical_design_and_build.gif" alt="CAD, laser cutting and 3D printing montage" width="400">](https://youtu.be/_w6RA95qtTo?t=16) <br> Mechanical design and build (2x speed) |
| [<img src="media/video/hardware_balancing.gif" alt="Cart holding the pendulum upright while being tapped" width="400">](https://youtu.be/g8Z_5CpKOOY?t=128) <br> Holding balance on the real cart | [<img src="media/video/hardware_testing_montage.gif" alt="Montage of hardware test runs" width="400">](https://youtu.be/_w6RA95qtTo?t=112) <br> Hardware testing and redesign iterations (2x speed) |
| [<img src="media/video/simulation_controller_comparison.gif" alt="Simulated PID, pole placement, LQR and LQI controllers" width="400">](https://youtu.be/g8Z_5CpKOOY?t=6) <br> Simulated controllers: PID, pole placement, LQR, LQI (2x speed) | |

## Highlights from the Report

| | |
|:---:|:---:|
| <img src="media/report/fig46-component-layout.jpg" alt="Component layout" width="420"><br>Component layout (CAD) | <img src="media/report/fig20-mealy-state-machine.png" alt="Mealy state machine" width="420"><br>Mission state machine around the unified LQR controller |
| <img src="media/report/fig30-lqr-controller-behaviour-and-performance.png" alt="LQR controller behaviour" width="420"><br>LQR controller behaviour in simulation | <img src="media/report/fig54-mission-a-best-stabilisation.png" alt="Mission A hardware diagnostic" width="420"><br>Mission A: best hardware stabilisation log and phase portrait |

All 56 report figures are in the [Report Figure Gallery](#report-figure-gallery) at the bottom of this page and in [`media/report/`](media/report).

## Setup

On windows + conda, create the conda environment to run this simulation using the following command
```
conda env create -f conda-env.yml
```
Otherwise, you can use the `requirements.txt` which should achieve parity, but may have issues on some systems - for instance, casadi needs to be installed via conda-forge if using conda.

>If you already have an enviromnent and `conda-env.yml` updates, run `
conda env update -f python_modelling/conda-env.yml --prune` with the enviroment active to update it.

## Running the scripts


Instructions for running the individal elements are in the `dynamic_visualiser/` and `python_modelling/` directories. 

> Note when testing the PID that it currently only responds to the angle element of state - a second coupled or encompassing PID would be needed to control position, which we do not have an implementation for.


## Controller Performance

This version of the project uses coulomb friction and a voltage deadband to try and mimic the real hardware for improved tuning. This can all be configured from  `python_modelling/config.py` which drives both the `python_modelling/main.py` simulation, and the `dynamic_visualiser/main_interactive.py` GUI visualiser.

The relevant parameters are `motor_deadband_voltage` and `cart_coulomb_friction`. Zeroing both of these terms will provide optimum controller performance, as most of them cannot naturally account for these effects, requiring manual tuning. 

## Simulation Examples

These were rendered from `python_modelling/main.py`

### Mission A (disturbance sequence)
![Mission A](animations/mission_A_LQRController.gif)

### Mission B
Starting from a 15 degree angle
![Mission B](animations/mission_B_15_LQRController.gif)

### Mission C
![Mission C](animations/mission_C_LQRController.gif)

## Hardware Implementation

The hardware controller for the real inverted pendulum on the ESP32 is implemented using a **Hybrid Intelligence** approach via **CasADi**.
The mathematical estimators (Extended Kalman Filter) and the Linear Quadratic Regulator control action are automatically generated as highly optimised C++ operations from the core Python models.

### Hardware Workflow (3 Steps)
Because the motor physics and the cart kinematics are inherently different problems, the hardware deployment is split into three completely isolated steps:
1. **Characterise** (`arduino/MotorKalmanEstimation/`)**: Use these scripts first, according to their respective READMEs. These assess the fundamental electrical traits ($R, L, K_e, K_t$) of the motors.
2. **Generate (`python_modelling/generate_pendulum_ekf_lqr.py`)**: Put those printed traits into the script and generate the C++ mathematical functions.
3. **Balance (`arduino/inverted_pendulum_control/`)**: The final controller. Gains will likely still require tuning, but this should help speed that up

## Report Figure Gallery

Every figure from the final report, grouped by section. Click a section to expand it.

<details>
<summary><b>Project planning</b> (Figures 1–17)</summary>

**Figure 1:** Timeline of submission

<img src="media/report/fig01-timeline-of-submission.png" alt="Figure 1: Timeline of submission" width="790">

**Figure 2:** Functional team structure

<img src="media/report/fig02-functional-team-structure.png" alt="Figure 2: Functional team structure" width="800">

**Figure 3:** Morphological chart

<img src="media/report/fig03-morphological-chart.png" alt="Figure 3: Morphological chart" width="800">

**Figure 4:** Initial design concepts

<img src="media/report/fig04-initial-design-concepts.png" alt="Figure 4: Initial design concepts" width="798">

**Figure 5:** Functional mind map

<img src="media/report/fig05-functional-mind-map.png" alt="Figure 5: Functional mind map" width="800">

**Figure 6:** Physical mind map: mechanical and electrical subsystems

<img src="media/report/fig06-physical-mind-map.png" alt="Figure 6: Physical mind map" width="576">

**Figure 7:** WBS: overview and in-depth example (Requirements & Systems Engineering)

<img src="media/report/fig07-wbs-overview-and-in-depth-example.png" alt="Figure 7: WBS" width="800">

**Figure 8:** RBS: overview

<img src="media/report/fig08-rbs-overview.png" alt="Figure 8: RBS" width="800">

**Figure 9:** RBS: in-depth example (Software)

<img src="media/report/fig09-rbs-in-depth-example.png" alt="Figure 9: RBS" width="705">

**Figure 10:** A-B-M estimates, TE and sigma (days)

<img src="media/report/fig10-table-of-a-b-m-estimates-te.png" alt="Figure 10: A-B-M estimates, TE and sigma (days)" width="800">

**Figure 11:** Network diagram overview

<img src="media/report/fig11-network-diagram-overview.png" alt="Figure 11: Network diagram overview" width="800">

**Figure 12:** Slack overview

<img src="media/report/fig12-slack-overview.png" alt="Figure 12: Slack overview" width="800">

**Figure 13:** Slack: in-depth example (Project Management & Planning)

<img src="media/report/fig13-slack-in-depth-example.png" alt="Figure 13: Slack" width="704">

**Figure 14:** Critical path (critical activities in red)

<img src="media/report/fig14-critical-path-for-project.png" alt="Figure 14: Critical path (critical activities in red)" width="800">

**Figure 15:** Gantt chart overview

<img src="media/report/fig15-gantt-chart-overview.png" alt="Figure 15: Gantt chart overview" width="800">

**Figure 16:** WBS in table format (left), Gantt chart in-depth example: Modelling & Simulation (right)

<img src="media/report/fig16-wbs-in-table-format.png" alt="Figure 16: WBS in table format (left), Gantt chart in-depth example" width="800">

**Figure 17:** RACI matrix extract (Project Management & Planning)

<img src="media/report/fig17-raci-matrix-extract.png" alt="Figure 17: RACI matrix extract (Project Management & Planning)" width="800">

</details>

<details>
<summary><b>Risk management & stakeholders</b> (Figures 18–19)</summary>

**Figure 18:** Ishikawa diagram

<img src="media/report/fig18-ishikawa-diagram.png" alt="Figure 18: Ishikawa diagram" width="800">

**Figure 19:** Power/interest grid of stakeholders

<img src="media/report/fig19-power-interest-grid-of-stakeholders.png" alt="Figure 19: Power/interest grid of stakeholders" width="532">

</details>

<details>
<summary><b>System design & MBSE (SysML)</b> (Figures 20–28)</summary>

**Figure 20:** Mealy state machine mapping mission phases to the unified continuous LQR controller

<img src="media/report/fig20-mealy-state-machine.png" alt="Figure 20: Mealy state machine mapping mission phases to the unified continuous LQR controller" width="800">

**Figure 21:** Block Definition Diagram (BDD)

<img src="media/report/fig21-block-definition-diagram.png" alt="Figure 21: Block Definition Diagram (BDD)" width="800">

**Figure 22:** Internal Block Diagram (IBD)

<img src="media/report/fig22-internal-block-diagram.png" alt="Figure 22: Internal Block Diagram (IBD)" width="800">

**Figure 23:** Activity Diagram (ACT)

<img src="media/report/fig23-activity-diagram.png" alt="Figure 23: Activity Diagram (ACT)" width="800">

**Figure 24:** Sequence Diagram (SD)

<img src="media/report/fig24-sequence-diagram.png" alt="Figure 24: Sequence Diagram (SD)" width="800">

**Figure 25:** State Machine Diagram (STM): microcontroller Standby/Idle and Active Control (1000 Hz LQR/LQI loop) states

<img src="media/report/fig25-state-machine-diagram.png" alt="Figure 25: State Machine Diagram (STM)" width="800">

**Figure 26:** Use Case Diagram (UC)

<img src="media/report/fig26-use-case-diagram.png" alt="Figure 26: Use Case Diagram (UC)" width="800">

**Figure 27:** Parametric Diagram (PAR)

<img src="media/report/fig27-parametric-diagram.png" alt="Figure 27: Parametric Diagram (PAR)" width="800">

**Figure 28:** Package Diagram (PKG)

<img src="media/report/fig28-package-diagram.png" alt="Figure 28: Package Diagram (PKG)" width="800">

</details>

<details>
<summary><b>Modelling, simulation & control</b> (Figures 29–36)</summary>

**Figure 29:** Cart-pendulum system diagram

<img src="media/report/fig29-cart-pendulum-system-diagram.png" alt="Figure 29: Cart-pendulum system diagram" width="273">

**Figure 30:** LQR controller behaviour and performance

<img src="media/report/fig30-lqr-controller-behaviour-and-performance.png" alt="Figure 30: LQR controller behaviour and performance" width="800">

**Figure 31:** PID controller behaviour and performance

<img src="media/report/fig31-pid-controller-behaviour-and-performance.png" alt="Figure 31: PID controller behaviour and performance" width="800">

**Figure 32:** MPC controller behaviour and performance

<img src="media/report/fig32-mpc-controller-behaviour-and-performance.png" alt="Figure 32: MPC controller behaviour and performance" width="800">

**Figure 33:** Pole placement controller behaviour and performance

<img src="media/report/fig33-pole-placement-controller-behaviour.png" alt="Figure 33: Pole placement controller behaviour and performance" width="800">

**Figure 34:** Algorithm timings (logarithmic timescale)

<img src="media/report/fig34-algorithm-timings.png" alt="Figure 34: Algorithm timings (logarithmic timescale)" width="316">

**Figure 35:** State observer performance examples

<img src="media/report/fig35-state-observer-performance-examples.png" alt="Figure 35: State observer performance examples" width="798">

**Figure 36:** Cart driving force requirements

<img src="media/report/fig36-cart-driving-force-requirements.png" alt="Figure 36: Cart driving force requirements" width="619">

</details>

<details>
<summary><b>Electronics</b> (Figures 37–41)</summary>

**Figure 37:** Amplifying circuits (gain = 2 and gain = 5)

<img src="media/report/fig37-amplifying-circuits.jpg" alt="Figure 37: Amplifying circuits (gain = 2 and gain = 5)" width="648">

**Figure 38:** Initial and amplified current sensor test units

<img src="media/report/fig38-initial-and-amplified-current-sensor-test-units.jpg" alt="Figure 38: Initial and amplified current sensor test units" width="673">

**Figure 39:** Primary circuit

<img src="media/report/fig39-primary-circuit.png" alt="Figure 39: Primary circuit" width="790">

**Figure 40:** Current reading sub-circuit

<img src="media/report/fig40-current-reading-sub-circuit.png" alt="Figure 40: Current reading sub-circuit" width="446">

**Figure 41:** Approximate perf-board layouts

<img src="media/report/fig41-approximate-perf-board-layouts.jpg" alt="Figure 41: Approximate perf-board layouts" width="568">

</details>

<details>
<summary><b>Mechanical design & assembly</b> (Figures 42–50)</summary>

**Figure 42:** Drivetrain assembly

<img src="media/report/fig42-drivetrain-assembly.jpg" alt="Figure 42: Drivetrain assembly" width="648">

**Figure 43:** Pendulum mount: removable axle

<img src="media/report/fig43-pendulum-mount-removable-axle.jpg" alt="Figure 43: Pendulum mount" width="640">

**Figure 44:** Pendulum mount: removable pendulum

<img src="media/report/fig44-pendulum-mount-removable-pendulum.jpg" alt="Figure 44: Pendulum mount" width="640">

**Figure 45:** V-holder 3D CAD views

<img src="media/report/fig45-v-holder-3d-computer-aided-design-views.jpg" alt="Figure 45: V-holder 3D CAD views" width="788">

**Figure 46:** Component layout

<img src="media/report/fig46-component-layout.jpg" alt="Figure 46: Component layout" width="726">

**Figure 47:** Pendulum subsystem unit tests

<img src="media/report/fig47-pendulum-subsystem-unit-tests.jpg" alt="Figure 47: Pendulum subsystem unit tests" width="772">

**Figure 48:** Assembling the first half of the system

<img src="media/report/fig48-assembling-the-first-half-of-the-system.jpg" alt="Figure 48: Assembling the first half of the system" width="602">

**Figure 49:** Assembling the second half of the system

<img src="media/report/fig49-assembling-the-second-half-of-the-system.jpg" alt="Figure 49: Assembling the second half of the system" width="522">

**Figure 50:** Complete mechanical assembly

<img src="media/report/fig50-complete-mechanical-assembly.jpg" alt="Figure 50: Complete mechanical assembly" width="663">

</details>

<details>
<summary><b>System identification & hardware testing</b> (Figures 51–56)</summary>

**Figure 51:** System identification setup

<img src="media/report/fig51-system-identification-setup.jpg" alt="Figure 51: System identification setup" width="366">

**Figure 52:** Pendulum swing test data (encoder position vs time)

<img src="media/report/fig52-pendulum-swing-test-data.png" alt="Figure 52: Pendulum swing test data (encoder position vs time)" width="790">

**Figure 53:** Automated CasADi simulation benchmark outputs highlighting system limits before physical deployment

<img src="media/report/fig53-casadi-simulation-benchmarks.png" alt="Figure 53: Automated CasADi simulation benchmark outputs highlighting system limits before physical deployment" width="800">

**Figure 54:** Mission A: best stabilisation diagnostic (40 Hz logging). Active bidirectional corrections are visible in the voltage trace; the phase portrait starts near the origin before escaping

<img src="media/report/fig54-mission-a-best-stabilisation.png" alt="Figure 54: Mission A" width="800">

**Figure 55:** Mission A: additional diagnostics. The 40 Hz run (left) repeats the initial stabilisation pattern; the 250 Hz run (right) diverges, showing that serial logging overhead degraded control

<img src="media/report/fig55-mission-a-additional-diagnostics.png" alt="Figure 55: Mission A" width="800">

**Figure 56:** Mission B: deep fall recovery attempts from three starting angles (40 Hz logging). Continuous +12 V saturation fails to arrest a 1° lean, pointing to the mechanical plant as the limiting factor

<img src="media/report/fig56-mission-b-deep-fall-recovery.png" alt="Figure 56: Mission B" width="800">

</details>
