# MORP: Autonomous Modular Robot Vacuum Cleaner

Simulation code of our Graduation Project I, OSTİM Technical University, Electrical and Electronics Engineering, 2026-2027.

MORP is a mobile robot platform with a removable vacuum module. The robot maps a room with a 2D LiDAR, finds its position in the saved map and cleans the floor in parallel lanes. No hardware has been built yet, so all results here come from simulation.

## Contents

| Folder | Content |
|---|---|
| `webots/controllers/supurge` | Robot program in C. It reads only the sensors and does not know its true position. |
| `webots/controllers/hakem` | Measuring program in C. It knows the true position and computes the coverage, but sends nothing to the robot. |
| `webots/worlds` | Four Webots worlds |
| `results` | Recorded results of the four runs: summaries, coverage logs, top views and the LiDAR map |

Files of the robot program:

| File | Task |
|---|---|
| `supurge.c` | Mission sequence, odometry, lane tracking |
| `harita.c` | Occupancy grid map and scan matching |
| `plan.c` | Lanes with 16.2 cm spacing, A* path, wall pass |
| `taban.c` | Safety: bumper, cliff, lost command (200 ms), blocked wheel |

## How to run

1. Install [Webots](https://cyberbotics.com) R2027a.
2. Open `webots/worlds/1_supurge.wbt`.
3. Build `supurge.c` and `hakem.c` with the gear button in the text editor, then reload the world.
4. Press play. The results are written to `webots/sonuclar`.

| World | Scenario |
|---|---|
| `1_supurge.wbt` | Normal cleaning |
| `2_yeni_engel.wbt` | A box that is not in the map appears after 60 s |
| `3_odometri.wbt` | Cleaning without the LiDAR, for comparison |
| `4_rapor_odasi.wbt` | Normal cleaning, room without the armchair |

A detailed guide in Turkish is in `webots/OKU_BENI.txt`.

## Results

| Run | Coverage, mouth and side brush | Time | Contacts |
|---|---|---|---|
| Normal cleaning | 96.2 % | 12.2 min | 0 |
| New box | 96.0 % | 12.9 min | 0 |
| Without LiDAR (odometry only) | 51.0 % | 15.0 min, time limit | 204 |
| Room without the armchair | 96.0 % | 12.3 min | 0 |

These are single runs. Without the LiDAR the position error grew to 330 cm, so the robot lost its lanes. That case varies strongly from run to run.

Normal cleaning, seen from above (green: mouth, yellow: side brush only):

![Normal cleaning, top view](results/ustten_supurge.png)

The same task without the LiDAR:

![Cleaning without the LiDAR, top view](results/ustten_odometri.png)

## Limits

Coverage is the floor area that the mouth or the brush passed over. Suction and dirt collection are not simulated. The floor is flat, without carpets or thresholds. This model does not use SLAM Toolbox, AMCL or Nav2; it contains simpler C versions of the same methods.

## Team

Mustafa Berkay Aydın, Ahmet Taylan İlyasoğlu, Yusuf Kazimoğlu, İbrahim Yasin Aşıcı

Supervisor: Assoc. Prof. Dr. Şenol Gülgönül
