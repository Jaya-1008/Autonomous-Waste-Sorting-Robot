\# Autonomous Mobile Manipulator for Intelligent Waste Collection and Sorting



A simulation-based autonomous waste collection and sorting system developed using \*\*KUKA YouBot in Webots R2025a\*\*.



\## Project Overview



This project demonstrates an autonomous mobile manipulator that identifies waste objects, navigates through an environment, picks them up, and transports them to the appropriate sorting bins.



The system combines computer vision, path planning, robot navigation, and robotic arm manipulation to perform waste collection and sorting in a simulated environment.



\## Key Features



\- \*\*Waste Detection and Classification:\*\* Camera-based detection and classification of waste objects.

\- \*\*Path Planning:\*\* A\* algorithm for finding navigation paths.

\- \*\*PID Navigation:\*\* PID-based control for improving robot movement and navigation.

\- \*\*Robotic Arm Manipulation:\*\* Inverse kinematics-based arm movement for waste pickup.

\- \*\*Waste Transportation:\*\* Autonomous movement of collected waste.

\- \*\*Waste Sorting:\*\* Placement of waste into the corresponding bins.

\- \*\*Performance Evaluation:\*\* Comparison of different test scenarios using recorded videos, CSV data, and graphs.



\## System Workflow



1\. Detect and classify waste using the robot's camera.

2\. Identify the target waste object.

3\. Calculate a suitable path using the A\* algorithm.

4\. Navigate towards the target using PID control.

5\. Position the robotic arm and pick up the waste.

6\. Transport the waste to the appropriate sorting bin.

7\. Release the waste into the designated bin.



\## Test Scenarios



The project evaluates the robot under three different conditions:



| Test Case | Description |

|---|---|

| Ideal Scenario | Robot operation under ideal conditions. |

| Non-Ideal Without PID | Robot performance under disturbances without PID control. |

| Non-Ideal With PID and Re-planning | Robot performance with PID control and path re-planning. |



\## Technologies Used



\- \*\*Simulation:\*\* Webots R2025a

\- \*\*Robot:\*\* KUKA YouBot

\- \*\*Programming Language:\*\* Python

\- \*\*Algorithms:\*\* A\*, PID Control, Inverse Kinematics

\- \*\*Computer Vision:\*\* Camera-based waste detection and classification

\- \*\*Data Analysis:\*\* CSV data and performance graphs



\## Project Structure



```text

Autonomous-Waste-Sorting-Robot/

│

├── Project-2/

│   ├── controllers/

│   ├── protos/

│   ├── worlds/

│   ├── videos/

│   ├── results/

│   ├── documentation/

│   ├── README.md

│   └── START\_HERE.md

│

├── free-street-litter-sampler/

│

└── .gitignore

```



\## Documentation



Detailed project information and instructions are available below:



\- \[Getting Started and Running the Project](Project-2/START\_HERE.md)

\- \[Project Flowchart](Project-2/documentation/project\_flowchart.md)

\- \[Methodology](Project-2/documentation/methodology.md)

\- \[Performance Analysis](Project-2/documentation/performance\_analysis.md)

\- \[Final Project Report](Project-2/documentation/final\_report.md)



\## Simulation Results



The repository includes recorded simulation videos, experimental CSV files, and performance graphs for the three test scenarios.



Refer to the `Project-2/videos/` and `Project-2/results/` folders for the results.



\## Project Type



Academic project developed as part of the AI and Robotics coursework.



\*\*Note:\*\* This project is implemented and evaluated in a Webots simulation environment. It is not a physical robot deployment.

