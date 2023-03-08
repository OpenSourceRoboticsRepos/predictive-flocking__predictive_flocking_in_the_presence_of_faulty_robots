# Onboard Predictive Flocking of Quadcopter Swarm in the Presence of Obstacles and Faulty Robots


The Python scripts used for the simulation and quadcopter experiments are located in ```src``` folder.

Scripts needed for controlling the Tello quadcopter:

```tello.py``` : Tello Python Developer Kit

```telloz_drive.py``` : Motion Control Utility Functions

```tello_commander.py``` : Motion Commander

Scripts needed for gathering data from range and bearing sensor:

```tof_ranger.py```

```rel_pos_system.py```

Script needed for Kalman-based estimations in swarms setting:

```ekf_emb.py```

Script for moving robots using the Predictive Search Model, including simulation and quadcopter experiment parameters:

```predictive_flocking.py```