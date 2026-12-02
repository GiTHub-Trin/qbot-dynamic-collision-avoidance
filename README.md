# Autonomous Dynamic Collision Avoidance for a Differential-Drive Robot

MATLAB simulation of a decentralized, line-of-sight (LOS) collision avoidance planner. It was developed for the Quanser QBot platform. The ego robot (Bot 3) navigates from a start point to a goal while avoiding two independent, randomly wandering robots, with no communication, no map and no iterative optimizer.

## How it works

Each 0.1 s step (10 Hz), Bot 3:

1. **Senses obstacles** within a 2.5 m range and a 220° field of view. An obstacle hidden behind the other robot is not detected (LOS occlusion check).
2. **Samples 73 candidate headings** (5° steps over 360°) and projects a 1.0 m lookahead ray for each.
3. **Scores each heading** using:
   - a goal-progress reward,
   - a non-linear barrier penalty when predicted clearance drops below `safeDistance` (0.65 m),
   - a steering-smoothness penalty.
4. **Picks the highest-scoring heading** and turns toward it, limited to 1.8 rad/s.
5. **Throttles speed** (nominal 0.45 m/s) when an obstacle is within 1.0 m.

## Parameters

| Parameter | Value |
|---|---|
| Arena | 6 m x 6 m |
| Start / goal | (0.5, 0.5) m / (5.5, 5.5) m |
| Obstacle speeds | 1.0 m/s and 1.5 m/s |
| Robot radius | 0.17 m |
| Safe distance | 0.65 m |
| Max turn rate | 1.8 rad/s |
| Time step | 0.1 s |

## Run

Open the script in MATLAB and run it. No toolboxes beyond base MATLAB are needed. The animation shows the robots, the sensor field of view and the detected-obstacle rays. The run ends when Bot 3 is within 0.25 m of the goal or after 120 s. Obstacle motion is random, so each run differs.

## Note on the rest of the project

Most of the project work, including the Simulink models and the other scripts, is on a lab PC. Personal laptops could not run the Quanser QUARC blocks and communication protocol, which require a license. This repository contains only the standalone MATLAB simulation.
