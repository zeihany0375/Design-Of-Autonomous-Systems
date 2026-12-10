# WP04 – Control design and implementation

This folder holds all work of work package 4 (WP04): the path-tracking controller of the robot.
It is for the team, the teaching assistants and the examiners.
The controller is dynamic feed-forward + gain-scheduled linear–quadratic regulator (LQR) + latency compensator, with motor voltages as output.
**Status: setup only.** Implementation is blocked until the MATLAB reference `amrSim.m` is added (see [WP04_PLAN.md](WP04_PLAN.md)).

## Start here

1. [WP04_PLAN.md](WP04_PLAN.md): the approved plan, the environment check and the progress so far.
2. [WP04_Simple/WP04_Simple/Controller_Summary.md](WP04_Simple/WP04_Simple/Controller_Summary.md): why this controller was chosen.

## What is in this folder

| Path | What it is |
|---|---|
| [WP04_PLAN.md](WP04_PLAN.md) | Approved plan with ticked-off steps and the environment check |
| [WP04_Simple/WP04_Simple/](WP04_Simple/WP04_Simple/) | Existing MATLAB controller studies (reference only) |
| [WP02_Modeling/WP02_Modeling/](WP02_Modeling/WP02_Modeling/) | WP02 robot model (background only) |
| [.gitignore](.gitignore) | Keeps archives, `.mat` files and build output out of git |

Files still to come (from the plan): `WP04_INTERFACES.md`, `matlab/`, `docs/`, `results/` and the ROS 2 package `../src/amr_control`.
