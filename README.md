# Cooperative Robotics — Task-Priority Inverse Kinematics (iCAT)

MATLAB implementations of **Inequality Control Objectives Task-Priority Inverse Kinematics (iCAT)** for underwater mobile manipulation and dual-arm bimanual/cooperative manipulation, developed for the MSc in Robotics Engineering *Cooperative Robotics* course at the University of Genoa.

All three control architectures run in real time in MATLAB (`dt = 0.005 s`) and communicate over **UDP** with external 3D simulators (**Unity** for the underwater environment and **PyBullet** for the dual Franka Emika Panda cell).

---

## 1. Underwater Vehicle-Manipulator System (UVMS) Mission

**Directory:** [`1_uvms_mission/`](1_uvms_mission/)

Implements a unified iCAT task-priority controller (`ActionManager.m`, `RobustMain.m`) for a 6-DoF underwater vehicle equipped with a robotic manipulator executing a three-phase seabed inspection and intervention mission in Unity:

1. **Safe Navigation (`IDX_NAV`):** Navigates toward the target area with task priority `{TaskAltitude, TaskOrientation, TaskPosition}`.
2. **Landing & Target Alignment (`IDX_LAND`):** Aligns vehicle heading toward the seabed nodule and descends with `{TaskHorizontalAttitude, TaskAlign, TaskLand, TaskPosition, TaskProximityBoundary}`. Includes an online workspace reachability check (`rmax = 1.5 m`) that automatically repositions the vehicle goal along the target direction if the nodule lies outside the manipulator's reachable envelope, alongside `TaskProximityBoundary` to prevent collisions or out-of-reach landings.
3. **Fixed-Base Manipulation (`IDX_MANIP`):** Locks vehicle motion via `TaskStopVehicle` as top priority while guiding the end-effector to the nodule pose with `TaskTool`.

**Smooth Inequality Activations:** Safety tasks use continuous bell-shaped activation functions (`IncreasingBellShapedFunction.m` / `DecreasingBellShapedFunction.m`) to ensure smooth transitions without chatter:
- **`TaskAltitude`:** activates smoothly between `2.0 m` and `3.0 m` above the seabed.
- **`TaskHorizontalAttitude`:** enforces zero roll/pitch attitude with activation thresholds between `0.1 rad` and `0.2 rad`.

![UVMS vehicle and tool velocities across Navigation, Landing, and Manipulation phases](images/uvms_velocities.png)

---

## 2. Bimanual Manipulation — Dual Franka Emika Panda

**Directory:** [`2_bimanual_manipulation/`](2_bimanual_manipulation/)

Implements a **14-DoF centralized iCAT TPIK** controller (`main.m`, `BimanualManipulatorManager.m`, `bimanual_sim.m`) treating two opposing 7-DoF Franka Emika Panda arms (left arm base at world origin $I_4$, right arm base offset by `[1.06, -0.01, 0] m` and rotated by $180^\circ$ around $z$) as a single unified kinematic chain streaming joint states to PyBullet over UDP.

### Mission Phases & Task Hierarchy
1. **Go To Grasping Point:** Moves both end-effectors to opposing grasp frames on a `0.10 m` rigid object (`{JointLimitTask, ToolAltitudeLimit, tool_task}`).
2. **Bimanual Manipulation:** Transports the object to the target pose under the priority hierarchy:
   - **Rigid Grasp Constraint (`RigidConstrTask`):** Binary top-priority equality constraint coupling the two arms via the composite Jacobian $J_{	ext{rigid}} = [J_{o,L}, -J_{o,R}]$ so that both tools induce identical object twist ($\dot{x}_{o,L} - \dot{x}_{o,R} = 0$).
   - **Safety Tasks:** `JointLimitTask` (joint-range avoidance on all 14 joints) and `ToolAltitudeLimit` (`0.15 m` minimum end-effector altitude safety floor).
   - **Object Motion (`ObjectTask`):** Drives the grasped object frame toward the desired pose $wT_{og}$.
3. **Stop Manipulation:** Safely halts both arms via `StopTask` while keeping altitude safety active.

![Dual Franka Emika Panda arms in bimanual grasping pose in PyBullet](images/franka_bimanual_grasp.png)

![Bimanual manipulation simulation results showing constant 0.10 m rigid grasp constraint and velocity tracking](images/bimanual_results.png)

---

## 3. Cooperative Manipulation — Distributed Dual Franka Panda

**Directory:** [`3_cooperative_manipulation/`](3_cooperative_manipulation/)

Implements a **decentralized two-stage TPIK** architecture (`main.m`, `MissionManager.m`, `coop_sim.m`) coordinating two independent 7-DoF Franka Emika Panda controllers to manipulate a `0.06 m` rigid object without forming a centralized 14-DoF Jacobian:

1. **Stage 1 — Non-Cooperative Velocity Estimation (`TPIK1`):** Each arm independently solves its local iCAT hierarchy (`{ToolAltitudeLimit, JointLimitTask, ObjectTask}`) to compute feasible non-cooperative joint velocities $\dot{q}_{L,	ext{nc}}, \dot{q}_{R,	ext{nc}}$ and corresponding object-frame Cartesian twists $\dot{x}_L = J_{o,L}\dot{q}_{L,	ext{nc}}$ and $\dot{x}_R = J_{o,R}\dot{q}_{R,	ext{nc}}$.
2. **Consensus Velocity Fusion:** Each arm computes an adaptation weight measuring deviation from the desired object velocity $\dot{x}_{	ext{ref}}$:

   $$\mu_i = \mu_0 + \|\dot{x}_{	ext{ref}} - \dot{x}_i\|, \qquad \dot{\hat{x}} = rac{\mu_L \dot{x}_L + \mu_R \dot{x}_R}{\mu_L + \mu_R}$$

   giving higher authority to the arm currently constrained by joint or altitude limits. Using the range-space projectors $H_i = J_{o,i} J_{o,i}^{\dagger}$ and the cooperative constraint matrix $C = [H_L, -H_R]$, the consensus velocity $\dot{\hat{x}}$ is projected onto the shared feasible motion subspace.
3. **Stage 2 — Cooperative Constraint Execution (`TPIK2`):** Each arm executes a second local iCAT solve prioritizing `CooperativeRigidConstrTask` followed by local safety tasks (`ToolAltitudeLimit`, `JointLimitTask`). When one arm encounters a joint or altitude limit, the partner arm smoothly accommodates the constrained velocity while maintaining the rigid `0.06 m` inter-tool distance.

![Cooperative manipulation simulation results comparing non-cooperative vs cooperative velocities and constant 0.06 m tool distance](images/cooperative_results.png)

---

## Repository Structure

```text
cooperative_robotics/
├── 1_uvms_mission/                 # Exercise 1: UVMS Navigation, Landing & Manipulation (Unity)
│   ├── RobustMain.m                # Main mission entry point
│   ├── ActionManager.m             # iCAT action switching & task-priority solver
│   ├── UvmsModel.m / UvmsSim.m     # UVMS kinematics & discrete-time simulator
│   ├── UnityInterface.m            # UDP communication with Unity underwater scene
│   ├── SimulationLogger.m          # Trajectory & activation plotting
│   ├── icat/                       # Core iCAT solver & regularized pseudo-inverse
│   ├── robust_robot/               # Manipulator FK & Jacobian
│   ├── tasks/                      # TaskAltitude, TaskHorizontalAttitude, TaskLand, TaskProximityBoundary, TaskStopVehicle, TaskTool, ...
│   └── tools/                      # Bell-shaped activations, CartError, VersorLemma, rotations
├── 2_bimanual_manipulation/        # Exercise 2: Centralized 14-DoF Bimanual Franka Panda (PyBullet)
│   ├── main.m                      # Main simulation entry point
│   ├── BimanualManipulatorManager.m
│   ├── bimanual_sim.m / panda_arm.m
│   ├── UDP_interface.m             # UDP interface to PyBullet visualizer
│   ├── icat/                       # Core iCAT routines
│   ├── tasks/                      # RigidConstrTask, JointLimitTask, ToolAltitudeLimit, ObjectTask, tool_task, StopTask
│   └── tools/                      # Kinematic helpers & activation functions
├── 3_cooperative_manipulation/     # Exercise 3: Distributed Two-Stage Cooperative Franka Panda (PyBullet)
│   ├── main.m                      # Two-stage TPIK1 + consensus + TPIK2 loop
│   ├── MissionManager.m            # Phase manager
│   ├── coop_sim.m / panda_arm.m    # Independent dual-arm kinematics & integration
│   ├── UDP_interface.m             # UDP interface to PyBullet visualizer
│   ├── icat/                       # Core iCAT routines
│   ├── tasks/                      # CooperativeRigidConstrTask, JointLimitTask, ToolAltitudeLimit, ObjectTask, tool_task, StopTask
│   └── tools/                      # Rigid grasp constraint & kinematic utilities
└── images/                         # Simulation plots and visualizer screenshots
```

---

## Tools & Technologies

- **MATLAB** & **Robotics System Toolbox** (kinematic modeling, Franka Panda `panda.mat`, regularized damped pseudo-inverse & iCAT solver)
- **Unity** (real-time 3D underwater UVMS simulator over UDP)
- **PyBullet** (real-time 3D dual Franka Emika Panda visualizer over UDP)
- **UDP Networking** (`UnityInterface.m`, `UDP_interface.m`)

---

## How to Run

### Prerequisites
- MATLAB (with Robotics System Toolbox)
- Unity underwater simulator executable (for Exercise 1)
- PyBullet dual-Panda visualizer (for Exercises 2 & 3)

### Exercise 1 — UVMS Mission
1. Launch the Unity underwater simulator listening on `127.0.0.1`.
2. In MATLAB, set the working directory to `1_uvms_mission/` and run:
   ```matlab
   RobustMain
   ```

### Exercise 2 — Bimanual Manipulation
1. Launch the PyBullet dual-Panda visualizer.
2. In MATLAB, set the working directory to `2_bimanual_manipulation/` and run:
   ```matlab
   main
   ```

### Exercise 3 — Cooperative Manipulation
1. Launch the PyBullet dual-Panda visualizer.
2. In MATLAB, set the working directory to `3_cooperative_manipulation/` and run:
   ```matlab
   main
   ```

---

## Authors

- **Lorenzo Penna**
- **Alessandro Vercellino**
