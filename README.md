<div align="center">

# Humanoid Line Feeding: a simulation-based feasibility study

**Can a humanoid robot take over a manual line-feeding station in a real factory, and keep up with the line?**

`NVIDIA Isaac Sim` · `PhysX` · `MuJoCo` · `Digital twin` · `Inverse kinematics` · `Motion planning` · `RGB-D perception` · `End-effector design`

<img src="media/cycle.gif" width="80%" alt="The humanoid picks two bars from the rack, turns and places them on the conveyor">

<sub>One full two-bar cycle in the physics simulation (3× speed).</sub>

</div>

---

## TL;DR

| | |
|---|---|
| **Task** | Pick steel stabilizer bars (1.0–1.5 m long, 1.7–3.9 kg, 8 product variants) from a cantilever rack and place them on the infeed conveyor of a production line |
| **Robot** | AgiBot G2, a wheeled humanoid (dual 7-DoF arms, actuated torso), modelled from its official URDF |
| **Environment** | Digital twin of the real work cell, reconstructed from a handheld video scan |
| **Constraint** | Every result respects the robot's URDF joint, velocity (70 %) and torque limits. No "magic" robot |
| **Outcome** | **100/100 bars placed in 50 consecutive cycles, about 18 s per bar (≈ 200 bars/h)**, matching the ~19 s/bar of the manual station |
| **Key moves** | Cell re-layout + motion redesign (**~3× faster cycle**), then a **custom passive fork tool** that carries two bars per cycle |

> All results come from physics simulation, not from tests on a physical robot. The open assumptions are listed
> [below](#what-simulation-cannot-tell-yet).

---

## Contents

1. [The problem](#1-the-problem)
2. [Building the digital twin](#2-building-the-digital-twin)
3. [Choosing the robot](#3-choosing-the-robot)
4. [The simulation pipeline](#4-the-simulation-pipeline)
5. [Iteration 1: is it feasible at all?](#5-iteration-1-is-it-feasible-at-all)
6. [Iteration 2: making it fast](#6-iteration-2-making-it-fast)
7. [Iteration 3: two bars at a time](#7-iteration-3-two-bars-at-a-time)
8. [Results](#8-results)
9. [What simulation cannot tell (yet)](#what-simulation-cannot-tell-yet)
10. [Tech stack and my role](#tech-stack-and-my-role)

---

## 1. The problem

At the head of a production line, an operator picks bent steel bars off a rack and lays them across the two beams of
the line's infeed conveyor, one every ~19 seconds. The question was whether a general-purpose humanoid could do the
same job **in the existing cell**, without rebuilding the line around it.

What makes it hard:

- **The parts are long, heavy and awkward.** A bar is up to 1.5 m wide with bent ends, and it has to be held level
  with both hands. On the conveyor its bent ends must point toward the machine.
- **The robot's limits are tight.** At the rack height, holding a few kilograms at arm's length loads the torso
  joints close to their 50 N·m limit, so torque decides feasibility more than reach does.
- **The rack is cluttered.** Bars hang five deep on cantilever pins, with only a few centimetres between the bar to
  pick and the next one.
- **The line sets the pace.** "It works" is not enough: it has to work at the line's rate.

<p align="center">
  <img src="media/cell_overview.jpg" width="85%" alt="Simulated cell: humanoid, rack with bars, scanned production line">
  <br><sub>The simulated cell: the robot, the rack (modelled), and the production line (reconstructed from a scan).</sub>
</p>

---

## 2. Building the digital twin

The cell was reconstructed from a **handheld video walk-through** with my own scan-to-simulation pipeline:

1. **Capture**: about 5 minutes of phone video, plus a short AR scan that provides metric scale and gravity.
2. **Frame selection**: ~590 sharp, non-redundant frames picked automatically from the video.
3. **Structure-from-Motion (COLMAP)**: camera poses with 0.92 px reprojection error.
4. **Neural surface reconstruction (Gaussian-splatting-based)**: a dense mesh of the area.
5. **Metric scale, levelling and cleanup**: a 14 × 13 m area with a continuous floor, the ceiling and debris removed,
   and a floor drifting 16° from the AR "vertical" re-levelled on the floor plane itself.
6. **Navigation map** (5 cm cells): 133 m² of drivable floor, with "never scanned" kept separate from "free".
7. **Physics colliders** (height field + convex decomposition) and an **Isaac Sim USD scene**.

Some things a photo scan cannot capture. Thin pins come out as membranes and stacked bars come out fused, and a scan is one static
collider that nothing can lift. So I **cut the rack out of the scan and rebuilt it parametrically**, with every
dimension (pin heights, spacing, plinth) **measured on the scan**. The bars were imported from CAD as rigid bodies
with their real masses. A physics settling test confirmed that every variant rests stably on the pins (< 3 mm drift in 3 s).

<p align="center">
  <img src="media/cell_top_view.jpg" width="70%" alt="Top view of the final cell layout">
  <br><sub>Final layout from above: the rack is rotated 75° beside the robot, so the turn to the conveyor is ~105° instead of 180°.</sub>
</p>

---

## 3. Choosing the robot

The first phase ran in **MuJoCo** and compared three humanoids on the same task model: two bipeds and one wheeled
platform. The wheeled humanoid was selected for the detailed study, because a stable base and an actuated torso suit a
stationary, repetitive two-handed task.

<p align="center">
  <img src="media/platform_comparison_mujoco.jpg" width="95%" alt="MuJoCo comparison of three humanoid platforms">
</p>

The detailed study then moved to **NVIDIA Isaac Sim 6 (PhysX)**, for its contact physics, its RTX cameras
and its ability to load the scanned environment.

---

## 4. The simulation pipeline

I built a Python pipeline on top of Isaac Sim that runs complete, autonomous **episodes** (perceive → plan →
execute → measure) and logs everything needed to judge them.

```mermaid
flowchart LR
    P["Perception<br/>head RGB-D camera<br/>noise + depth holes"] --> D["Bar detection<br/>1-D Hough on the<br/>straight section"]
    D --> G["Grasp & task planning<br/>pick from below, both hands,<br/>bar kept level"]
    G --> K["Whole-body IK<br/>Pinocchio / Pink<br/>torso + 2 arms"]
    K --> C["Checks<br/>collision spheres · static torque<br/>vs URDF limits"]
    C --> X["Execution in PhysX<br/>70 % joint speed"]
    X --> L["Episode log<br/>outcome · phase times · torque peaks<br/>placement error · slip"]
    L -.->|sweeps across variants<br/>and parameters| G
```

- **Perception.** The bars are found from the robot's **head camera** only. The simulated sensor has realistic depth
  noise (2.5 mm at 1 m) and 50 % depth holes. A 1-D Hough transform locates each bar's straight section with ~1 mm error.
- **Planning.** Whole-body inverse kinematics over the torso and both arms (Pinocchio / Pink). The motion is split into
  phases (reach, rise, lift, withdraw, turn, place, release, return), and each phase is checked for collisions (sphere
  model, ≥ 25 mm clearance) and for **static torque against the URDF limits** before it is executed.
- **Execution and measurement.** Every episode runs in full physics. A structured JSON report records the outcome, the
  time of each phase, the peak torque and saturation of every joint, the bar's slip in the hand, the placement error on
  the conveyor, and any unexpected contacts. This made it possible to compare dozens of configurations on numbers rather than impressions.
- **Discipline.** Every figure in the reports is labelled **verified**, **estimated** or **assumed**, so a
  decision-maker can see exactly what rests on measurement and what rests on a guess.

<p align="center">
  <img src="media/head_camera_rack.jpg" width="45%" alt="Head camera view of the rack">
  <img src="media/head_camera_place.jpg" width="45%" alt="Head camera view during the place on the conveyor">
  <br><sub>What the robot sees: the rack before the pick (left), the two bars over the conveyor beams (right).</sub>
</p>

---

## 5. Iteration 1: is it feasible at all?

The robot stands at the rack, picks a bar **from below with both hands, palms up**, turns on the spot and places it
across the conveyor, keeping the bar level throughout.

- **5 of 8 variants** succeed with both front bars of the top level, and the other 3 with the first bar only.
- **The torso torque limit is what binds**, not the reach. The lower rack levels and the deeper bars fail because the
  torso gives way under URDF torque limits, wherever the base is placed. This set a clear requirement for
  the real cell: *bars must always be presented high and at the front*.
- The study also showed which **cell changes are needed** and which are not:
  - hang the bars reversed on the rack, so they arrive on the conveyor in the right orientation without regrasping;
  - remove the wrist cameras, whose housings come within millimetres of the pins;
  - drop the planned centring guides on the conveyor, since the robot alone places within 1.6–10.6 mm.
- But the cycle took **66–112 s per bar**: feasible, and far too slow.

---

## 6. Iteration 2: making it fast

The phase timings showed where the time went. I changed the cell and the motion together:

| Change | Effect |
|---|---|
| Rack rotated 75° next to the robot | the base turns ~105° instead of 180°. At 90° the bar end grazed a pin by 1 mm |
| Point-to-point approach and return | the elbow and wrist re-configuration before each pick disappears (approach ~22 s → < 0.5 s at steady state) |
| Overlapping phases (withdraw + rise + turn + position) | each merged segment re-checked for clearance and torque |
| Short 2 cm withdraw, lower drop height | no collisions between the bar ends and the conveyor |
| Base steps 8 cm toward the conveyor, torso lean capped at 12° | the placement stays within hip torque limits without the torso acting as a counterweight |

**Result: a full single-bar cycle of 28–36 s, against 66–112 s before (about 3× faster).** A useful finding:
raising the joint speed from 70 % to 100 % saved ≤ 0.1 s, because **the cycle is limited by torque, not speed**.

---

## 7. Iteration 3: two bars at a time

One bar per cycle still could not reach the line's rate. Picking two bars with the stock gripper failed: the open hand
does not fit between neighbouring bars, and sliding them together pushed the torque 33–55 % over the limit.

So I designed a **passive fork end-effector** that replaces the stock gripper on each wrist:

- **Two self-centring 90° V seats at a 90 mm pitch.** Any bar diameter in the product range centres itself, and
  the two bars stay separated.
- **No actuator.** With the palm up, gravity holds the bars in the seats and three guard teeth keep them in place
  sideways. To release, the hand lowers until the bars rest on the conveyor, then withdraws.
- **0.58 kg per hand in aluminium**, lighter than the stock gripper, so it adds no torque.
- It needs one thing from the cell: **the next pair always at the same height and pitch**. That requirement
  was handed over to the rack design (e.g. an elevator or a step feeder).

<p align="center">
  <img src="media/fork_drawing.png" width="60%" alt="Dimensioned cross-section of the fork tool">
</p>
<p align="center">
  <img src="media/fork_on_robot.jpg" width="32%" alt="Fork tools mounted on the robot">
  <img src="media/fork_closeup.jpg" width="32%" alt="Close-up of the fork tool">
  <img src="media/fork_bench_test.jpg" width="32%" alt="Bench test of the fork seats with two bars">
  <br><sub>Mounted on both wrists · close-up · seating check with two bars.</sub>
</p>

Two alternatives were designed and discarded in favour of the simpler fixed fork: a **variable-pitch fork** (lead-screw
seats, 57–130 mm, 0.75 kg) and a **wide parallel gripper** (0–170 mm stroke, 0.90 kg).

<details>
<summary><b>Discarded alternatives</b></summary>
<p align="center">
  <img src="media/alt_variable_pitch_fork.jpg" width="45%" alt="Variable-pitch fork concept">
  <img src="media/alt_wide_parallel_gripper.jpg" width="45%" alt="Wide parallel gripper concept">
</p>
</details>

### The final cycle

<p align="center">
  <img src="media/cycle_storyboard.jpg" width="100%" alt="Six phases of the two-bar cycle">
</p>

<p align="center">
  <img src="media/cycle_head_camera.gif" width="48%" alt="The cycle seen from the robot's head camera">
  <br><sub>The same cycle from the robot's head camera.</sub>
</p>

---

## 8. Results

<p align="center">
  <img src="media/chart_cycle_time.png" width="85%" alt="Time per bar across the three iterations, per variant">
</p>

**Endurance run: 50 consecutive two-bar cycles, 100 of 100 bars placed**, with no unexpected impacts and no
torso collapse. The median is 17.3 s per bar, the mean ≈ 18 s per bar including the simulated rack refills: **≈ 200 bars/h**
against ≈ 190 bars/h for the manual station.

<p align="center">
  <img src="media/chart_50_cycles.png" width="85%" alt="Seconds per bar over 50 consecutive cycles">
</p>

| Placement quality (100-bar run) | |
|---|---|
| Bar angle to the conveyor | 89.4–90.0° |
| Height error | 0–5 mm |
| Error along the bar axis | median 3–8 mm, max 10.5 mm |
| Peak actuator saturation | 0.8–2.1 % of the time |

Where the time goes in one steady-state cycle:

<p align="center">
  <img src="media/chart_cycle_phases.png" width="85%" alt="Phase breakdown of one cycle">
</p>

**Coverage across variants.** Four further variants completed consecutive two-bar cycles at 17–21 s per bar. The
heaviest variant (7.8 kg per pair) fails in the place phase. One bar family fails even with a single bar in the final
cell (wrist torque saturation) and needs a revised grasp. Both are documented, together with the next steps.

---

## What simulation cannot tell (yet)

I treated these as open items and did not fold them into the results:

- **Torque limits.** Only the URDF values were used (torso 50 N·m). The real robot's operating limits are not
  published and may be higher.
- **Base speed.** Rotation at 0.40 rad/s is assumed, and the turn is ~6 s of the cycle.
- **Joint friction** was zeroed in the two-bar runs, because the converted URDF value locked the joints unrealistically.
  Real friction still has to be identified.
- **Repeatability.** The 100-bar run covers one variant and one seed. The other variants have two consecutive cycles each.
- **Out of scope**: refilling the rack, the moving conveyor, and quality inspection.

---

## Tech stack and my role

I carried out the study end to end: scan and reconstruction of the cell, simulation pipeline, planning and
perception, end-effector design, analysis and reporting to the decision-makers.

| Area | Tools and techniques |
|---|---|
| Simulation | NVIDIA Isaac Sim 6 (PhysX, RTX sensors, USD), MuJoCo |
| Robotics | URDF, whole-body inverse kinematics (Pinocchio / Pink), phase-based motion planning, torque-feasibility checks, collision modelling |
| Perception | Simulated RGB-D head camera with a noise model, Hough-based detection |
| 3D reconstruction | COLMAP, Gaussian-splatting-based surface reconstruction, mesh processing, convex decomposition, navigation maps |
| Design | Parametric end-effector design (dimensioned drawings, STL), cell layout |
| Engineering | Python, batch experiment sweeps, structured logging, data analysis, technical reporting |

---

<sub>This repository is a portfolio write-up. Source code, CAD data and the raw scan belong to the original project and
are not included. Client, site and part names have been removed, and product variants are labelled A–E. Images and
figures © the author.</sub>
