# Foundations of Robotics — 3R Manipulator

MATLAB and Simulink study of a three-joint anthropomorphic arm, from manipulability and Cartesian trajectory planning to closed-loop inverse kinematics (CLIK) and control with a 1 kg payload.

## Requirements

Tested with MATLAB R2025b. Use **Simulink** for the models and **Symbolic Math Toolbox** to generate the dynamics functions. **Optimization Toolbox** is optional and is used only by `solve_initial_joint_position.m` (`fsolve`).

## Generate the six functions

Set the repository root as the MATLAB **Current Folder**. Run these commands once after cloning, before tasks 06–08.

```matlab
setup01_generate_robot_dynamics
setup02_generate_regressor_and_parameters
```

The first script writes `M_robot.m`, `C_robot.m`, `cijk_robot.m`, `g_robot.m` and `inverseDynamicsRobot.m`. The second writes `Y_robot_robust_full.m`. The files persist between MATLAB sessions.

## Run the tasks

Run the commands for each task in order, in the same MATLAB workspace. Plot scripts read the preceding simulation's outputs.

### 01 · Manipulability

```matlab
task01_plot_manipulability_ellipsoids
```

### 02 · Cartesian trajectory

```matlab
trajectory_planning_02
```

### 03 · Inverse and transpose Jacobian CLIK

The first command runs both the trajectory planner and `clik_invJ.slx`.

```matlab
task03a_run_inverse_jacobian_clik
sim('task03b_transpose_jacobian_clik')
task03c_compare_inverse_and_transpose_clik
```

### 04 · Pseudoinverse CLIK with manipulability optimization

```matlab
trajectory_planning_02
task04a_init_reduced_task_clik
sim('task04b_pseudoinverse_clik')
task04c_plot_reduced_task_clik
```

### 05–08 · Shared initialization

Start **each** of tasks 05–08 with these two commands, then run the corresponding block below.

```matlab
trajectory_planning_02
task05a_init_second_order_clik
```

**Tasks 06 and 07 need `rho0` in the workspace.** The planner clears it, so each block below runs `setup02_generate_regressor_and_parameters` after planning and before simulation. To skip symbolic regeneration, replace that command with running all sections from **Nominal parameters** to the end of the same script.

#### 05 · Second-order CLIK

```matlab
sim('task05b_second_order_clik')
```

To run `task05c_plot_second_order_clik` afterwards, first export `ym_2oc`, `ymdot_2oc`, `ey_2oc` and `eydot_2oc` as workspace timeseries. The supplied model does not export them by default.

#### 06 · Adaptive control

```matlab
setup02_generate_regressor_and_parameters
sim('task06a_adaptive_control')
task06b_plot_adaptive_control
```

#### 07 · Robust control with and without a boundary layer

```matlab
setup02_generate_regressor_and_parameters
sim('task07a_robust_control')
sim('task07b_robust_control_boundary_layer')
task07c_compare_robust_controllers
```

#### 08 · Task-space inverse dynamics with integral action

```matlab
task08a_init_task_space_control
sim('task08b_task_space_inverse_dynamics')
task08c_plot_task_space_control
```
