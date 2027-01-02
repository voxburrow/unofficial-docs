# PX4 diagrams

The diagrams of the PX4 Guide, redrawn from the originals as [Mermaid](https://mermaid.js.org) and described in words. kbbaker puts
the description where the guide has the picture. Each heading is the picture's file name.

## PX4_Architecture.svg

```mermaid
flowchart TD
  subgraph Drivers
    IMU[IMU drivers]
    GPS[GPS, optical flow, distance]
    RCIN[RC input]
  end
  subgraph Outside
    MAV[MAVLink]
    DDS[uXRCE-DDS]
  end
  subgraph Storage
    DB[(Missions, geofence)]
    PARAM[(Parameters)]
    LOG[Logging]
  end
  BUS{{uORB message bus}}
  subgraph Flight control
    HUB[Sensors hub]
    EST[Position and attitude estimator]
    RC[RC handling]
    CMD[State machine: commander]
    NAV[Autonomous flight: navigator]
    POS[Position controller]
    ATT[Attitude and rate controller]
    ALLOC[Control allocation]
    OUT[Output driver]
  end
  IMU -- raw IMU data --> HUB -- IMU data, airspeed --> EST
  GPS --> EST
  IMU -- gyro data --> ATT
  RCIN --> RC
  RC --> CMD & POS & ATT
  MAV <--> DB & CMD
  DB --> NAV
  CMD --> NAV & POS & ATT
  EST --> NAV & POS & ATT
  NAV -- position setpoints --> POS -- attitude setpoints --> ATT -- thrust and torque setpoints --> ALLOC -- motor and servo setpoints --> OUT
```

The diagram shows the modules and how data moves between them.

Drivers bring data in: IMU, GPS, airspeed, optical flow, distance sensors and the RC receiver. MAVLink and uXRCE-DDS connect to the outside world. Missions and geofences, parameters and logs are kept in storage. The uORB message bus connects them all.

The main path in flight:

1. The IMU drivers send raw data to the sensors hub, which handles failover between sensors and transforms the data.
2. The sensors hub sends IMU data and airspeed to the position and attitude estimator. GPS, optical flow and distance go to the estimator straight from their drivers.
3. The estimate goes to three places: the navigator, the position controller, and the attitude and rate controller.
4. The navigator, which flies missions and return to launch, sends position setpoints to the position controller.
5. The position controller sends attitude setpoints to the attitude and rate controller.
6. The attitude and rate controller also gets gyro data on a direct path that skips the estimator. It sends thrust and torque setpoints to control allocation.
7. Control allocation does the mixing and sends motor and servo setpoints to the output driver, which drives the motor controllers and servos.

The state machine, called the commander, handles arming and mode switching, and is connected to the navigator and both controllers. The pilot's stick input goes to the commander, the position controller, and the attitude and rate controller, so a pilot can enter the chain at different levels.

## PX4_High-Level_Flight-Stack.svg

```mermaid
flowchart LR
  S[Sensors] --> E[Position and attitude estimator]
  E --> N[Navigator] & P[Position controller] & A[Attitude and rate controller]
  N --> P --> A --> M[Mixer] --> X[Actuator]
  RC --> P & A
```

The diagram shows one chain: sensors, then the estimator, then the navigator, the position controller, the attitude and rate controller, the mixer and the actuators. The estimate goes to the navigator and to both controllers. The pilot's RC input can enter at the position controller or at the attitude and rate controller.

## architecture_xrce-dds_ros2.svg

```mermaid
flowchart LR
  subgraph Flight controller
    U[uORB topics] <--> C[uXRCE-DDS client]
  end
  subgraph Companion computer
    A[uXRCE-DDS agent] <--> R[ROS 2] <--> N[ROS 2 nodes]
  end
  C <-- UART, UDP, TCP or custom link --> A
```

The path of a message, in either direction: a uORB topic on PX4, the client, the link, the agent on the companion computer, ROS 2, and then the ROS 2 nodes.

## ekf_mag_type_selection_tree.png

```mermaid
flowchart TD
  V{Variable magnetic environment?}
  V -- no --> A[Magnetometer: auto or heading]
  V -- yes --> S{Static application?}
  S -- yes --> D[Dual GNSS compassing]
  S -- no --> G{Good magnetic field before arming?}
  G -- yes --> I[Magnetometer: init only]
  G -- no --> M{Manual takeoff?}
  M -- yes --> N[INS/GNSS compassing: none]
  M -- no --> D
```

- If the magnetic environment does not vary, use the magnetometer: automatic or magnetic heading.
- If it varies and the vehicle stays in place (a static application), use two GNSS antennas to measure heading.
- If it varies, the vehicle moves, and the field is good before arming, use the magnetometer only to initialize the heading.
- If the field is bad even before arming, it depends on the takeoff. With a manual takeoff, use no magnetometer and get the heading from GNSS and inertial data while moving. Without a manual takeoff, use two GNSS antennas.

## mc_control_arch.jpg

```mermaid
flowchart LR
  subgraph "Inertial frame, 50 Hz"
    P[Position control: P] -- velocity setpoint --> V[Velocity control: PID]
  end
  V -- acceleration setpoint --> T[Acceleration and yaw to attitude]
  Y([yaw setpoint]) --> T
  subgraph Body frame
    A[Angle control: P, 250 Hz] -- rate setpoint --> R[Angular rate control: PID, 1 kHz]
  end
  X([position setpoint]) --> P
  T -- attitude setpoint --> A
  T -- thrust setpoint --> M[Mixer]
  R -- roll, pitch and yaw commands --> M
```

The diagram shows four controllers in a row, each setting the goal of the next. Position control (P) turns a position setpoint into a velocity setpoint. Velocity control (PID) turns that into an acceleration setpoint. Both run at 50 Hz, in the inertial frame, which is fixed to the earth. Then the acceleration and the yaw setpoint are converted into an attitude and a thrust. Angle control (P, 250 Hz) turns the attitude setpoint into a rate setpoint, and angular rate control (PID, 1 kHz) turns that into roll, pitch and yaw commands for the mixer. These two work in the body frame, which moves with the vehicle. The thrust goes straight to the mixer, past the inner controllers. The closer a loop is to the motors, the faster it runs.

## mc_angular_rate_diagram.jpg

```mermaid
flowchart LR
  SP([rate setpoint]) --> E((error)) --> K1[gain K] --> P & I[limited integral, I]
  M([measured rate]) -- minus --> E
  M --> K2[gain K] --> L[low-pass filter] --> DT[derivative] --> D
  P --> S((sum))
  I --> S
  D -- minus --> S
  S --> LIM[limit] --> O([torque command])
```

The error is the rate setpoint minus the measured rate. It is multiplied by the gain K and feeds the proportional and the integral term. The derivative term does not use the error. It uses only the measured rate, low-pass filtered, and is subtracted, so it brakes the motion, and a sudden change of the setpoint does not make it jump. The sum is limited.

## mc_angle_diagram.jpg

```mermaid
flowchart LR
  SP([attitude setpoint]) --> R[reference model] -- reference attitude --> Q[error quaternion]
  C([current attitude]) --> Q --> G[gain 2P, with the sign of the magnitude] --> S((sum))
  R -- reference rate --> F[feedforward gain] --> L1[limit] --> S
  S --> L2[limit] --> O([rate setpoint])
```

Two paths add up to the rate setpoint. One compares the reference attitude with the current attitude and multiplies the error by the gain. The other takes the rate of the reference model itself, scaled and limited, as a feedforward. The sum is limited once more.

## mc_velocity_diagram.png

```mermaid
flowchart LR
  SP([velocity setpoint]) --> E((error)) --> P & I[integral, I]
  V([estimated velocity]) -- minus --> E
  V --> L[low-pass filter] --> DT[derivative] --> D
  P --> S((sum))
  I --> S
  D -- minus --> S
  S --> O([acceleration setpoint])
```

The proportional and the integral term work on the error between the velocity setpoint and the estimated velocity. As in the rate controller, the derivative term uses only the estimated velocity, low-pass filtered, and is subtracted.

## mc_position_diagram.png

```mermaid
flowchart LR
  SP([position setpoint]) --> E((error)) --> P --> L[limit] --> O([velocity setpoint])
  R([estimated position]) -- minus --> E
```

The difference between the position setpoint and the estimated position, multiplied by the gain, is the commanded velocity: the farther away, the faster, up to the limit.

## px4_mc_position_controller_diagram.png

```mermaid
flowchart LR
  SP([position setpoint]) --> E1((error)) --> P --> A1((sum)) -- velocity setpoint --> E2((error)) --> PID --> A2((sum)) --> O([acceleration setpoint])
  R([estimated position]) -- minus --> E1
  VF([velocity feedforward]) --> A1
  V([estimated velocity]) -- minus --> E2
  V --> PID
  AF([acceleration feedforward]) --> A2
```

The position controller's output and a velocity feedforward add up to the velocity setpoint. The velocity controller's output and an acceleration feedforward add up to the acceleration setpoint. With feedforward, a planned trajectory tells each loop directly what is coming, and the feedback only corrects what is left.

## tecs_in_context.svg

```mermaid
flowchart TD
  A([airspeed setpoint]) --> T[TECS]
  H([altitude setpoint]) --> T
  T --> TH([throttle setpoint]) & PI([pitch setpoint])
  L[L1 controller] --> RO([roll setpoint])
  TH & PI & RO --> C[Attitude controller]
```

The fixed-wing position controller has two parts that work side by side. TECS takes the airspeed and altitude setpoints and gives the throttle and pitch setpoints. The L1 controller gives the roll setpoint. Together they go to the attitude controller.

## TECS_throttle.png

```mermaid
flowchart LR
  SP([height and airspeed setpoints]) --> E[Energy calculations]
  E -- energy rate setpoint minus energy rate --> I[integrator] & D[damping]
  E -- energy rate setpoint --> F[feedforward, from cruise throttle]
  E -- energy error and rate --> U{Low energy? underspeed or uncommanded descent}
  I & D & F --> S((sum)) --> X{{switch}} --> T([throttle setpoint])
  U -- yes: maximum throttle --> X
  U -- yes: minimum airspeed as setpoint --> E
```

The height and airspeed setpoints are first turned into an energy and an energy rate that the aircraft should have. Three terms make the throttle: a feedforward that starts from the cruise throttle and estimates what the wanted energy rate needs, and an integrator and a damping term that correct the difference between the wanted and the actual energy rate. A fallback watches for low energy: flying too slowly, or sinking without being told to. Then it switches the throttle to its maximum and the airspeed setpoint to the minimum airspeed.

## TECS_pitch.png

```mermaid
flowchart LR
  SP([height and airspeed setpoints]) --> E[Energy calculations]
  E -- balance rate setpoint minus balance rate --> I[integrator] & D[damping]
  E -- balance rate setpoint --> F[feedforward]
  I & D & F --> S((sum))
  C([pitch up during climb-out]) --> S
  S --> G[gain and time constant] --> P([pitch setpoint])
```

The pitch loop has the same form as the throttle loop, but works on the energy balance rate instead of the total energy rate. A feedforward from the wanted balance rate, an integrator and a damping term are added up. During climb-out, extra pitch up is added. The result is scaled and becomes the pitch setpoint.

## px4_fw_attitude_controller_diagram.png

```mermaid
flowchart LR
  Q([attitude setpoint]) --> E1((error)) --> P -- roll and pitch rate --> R[rate setpoint]
  QE([estimated attitude]) -- minus --> E1
  Q --> TC[Turn coordination] -- pitch rate feedforward, yaw rate --> R
  VT([true airspeed]) --> TC
  R --> E2((error)) --> PI --> S1[scale by indicated airspeed] --> S((sum))
  W([estimated body rates]) -- minus --> E2
  R --> FF[feedforward] --> S2[scale by true airspeed] --> S
  S -- angular acceleration setpoint --> M[Mixer] --> V[Servos]
```

The roll rate setpoint comes from the attitude error alone. The pitch rate setpoint is the attitude error's part plus a feedforward from turn coordination. The yaw rate setpoint comes only from turn coordination, which uses the attitude setpoint and the true airspeed. Then the rate loop adds two paths: the PI controller on the rate error, scaled with indicated airspeed, and the feedforward of the rate setpoint, scaled with true airspeed. The sum is an angular acceleration, which the mixer turns into servo positions.

## VTOL_controller_diagram.png

```mermaid
flowchart LR
  MP[MC position controller] -- virtual attitude setpoint --> V[VTOL attitude controller]
  FP[FW position controller] -- virtual attitude setpoint --> V
  V -- attitude setpoint --> MA[MC attitude controller] & FA[FW attitude controller]
  MA -- in multicopter mode --> SW{{switch}}
  FA -- in fixed-wing or transition mode --> SW
  SW -- rate setpoint --> MR[MC rate controller] & FR[FW rate controller]
  MR & FR --> V
  V -- two sets of commands --> M[Mixer]
```

The signal passes the VTOL attitude controller twice. First, the multicopter and the fixed-wing position controllers both offer it an attitude setpoint, and it passes on the one that fits the mode. Then a switch picks whose rate setpoint counts: the multicopter attitude controller's in multicopter mode, the fixed-wing attitude controller's in fixed-wing flight and in transition. Both rate controllers get that same rate setpoint, and their outputs go back to the VTOL attitude controller, which blends them for the current mode and sends two sets of commands to the mixer. Tailsitters are the exception: in transition they use the multicopter attitude controller.

## mixing_overview.png

```mermaid
flowchart LR
  I([position setpoint]) --> G[Generic controllers: position to rate] -- desired torque and thrust --> A[Vehicle-specific output allocation: mixing] -- actuator commands --> V([vehicle])
```

So everything before the torque and thrust commands is the same for every vehicle, and only the allocation after them depends on the airframe.

## control_allocation_pipeline.png

```mermaid
flowchart LR
  R[Rate controller] -- torque setpoint --> C[Control allocation]
  R -- thrust setpoint --> C
  R -- flaps, airbrakes --> C
  F([failure detector status]) --> C
  C -- motors --> O[Output drivers: MAIN PWM, AUX PWM, UAVCAN]
  C -- servos --> O
  C -- servo trims --> O
  T[Commander or actuator test] -- test commands --> O
  X([landing gear, RC passthrough, MAVLink command, gimbal]) --> O
  O --> M([ESCs and servos])
```

The diagram shows two stages. In the first, control allocation takes torque, thrust, flaps and airbrakes from the rate controller, and the status of the failure detector, and publishes signals for motors, servos and servo trims. In the second, the output drivers (main PWM, auxiliary PWM and UAVCAN) pick from these topics what each physical output needs. Some signals skip control allocation and go straight to the output drivers: actuator tests, landing gear, RC passthrough, actuator commands from MAVLink, and the gimbal.

## precland-flow-diagram.png

```mermaid
flowchart TD
  ST([Start]) --> GO[Go to landing waypoint] --> B1{Beacon visible?}
  B1 -- yes --> AP[Approach horizontally]
  B1 -- no --> OP{Opportunistic precision landing?}
  OP -- yes --> FB[Fallback landing at current position]
  OP -- no --> MX{Search attempts and time used up?}
  MX -- yes --> FB
  MX -- no --> CL[Climb to search altitude] --> B2{Beacon visible?}
  B2 -- yes --> AP
  B2 -- no --> FB
  AP --> HC{Horizontally close?}
  HC -- no --> AP
  HC -- yes --> DE[Descend while staying above beacon]
  AP & DE --> BL{Beacon lost?}
  BL -- yes --> CG{Close to ground?}
  CG -- no --> MX
  CG -- yes --> FI[Final approach without the beacon]
  DE & FI & FB --> LA([Landed])
```

1. The vehicle flies to the landing waypoint. If it sees the beacon, it approaches horizontally until it is close, and then descends while staying above the beacon.
2. If it does not see the beacon at the waypoint, it depends on the mode. An opportunistic precision landing gives up at once and lands normally where it is. Otherwise the vehicle climbs to a search altitude and looks again. If it still sees no beacon, it lands normally.
3. If it loses the beacon during the approach or the descent, its height decides. Close to the ground, it finishes the landing without the beacon. Higher up, it goes back to searching, until the allowed attempts or the time are used up, and then lands normally.

## rtl_geofence_exclusion.jpg

Exclusion zone: the straight way home crosses a forbidden zone. The path goes around it, from corner to corner of a slightly larger polygon, and then straight home.

## rtl_geofence_inclusion.jpg

Inclusion zone: the allowed area has the shape of an L, with the vehicle at one end and home at the other. The path goes straight to the inner corner of a slightly smaller polygon, and from there home.

## rtl_cone.jpg

The cone stands on its tip at the destination and opens upwards: the closer the vehicle is to home, the less it has to climb. The cone ends at the return altitude. Near the tip a lower limit applies, the descent altitude.

## frame_heading.png

Three axes describe the orientation, and each has its own rotation. The x axis points forward, and turning about it is roll. The y axis points to the right, and turning about it is pitch. The z axis points down, and turning about it is yaw.
