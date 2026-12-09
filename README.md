# Adaptive Cruise Control with Simulink and Stateflow

A MATLAB/Simulink project developed for a practical control systems lab. The project models a vehicle following a lead vehicle, combines Stateflow supervisory logic with a proportional-derivative (PD) controller, and evaluates distance tracking, speed tracking, fault handling, and collision detection.

## Features

- Cruise control activation and deactivation, including start-stop interlocking.
- Parallel Stateflow states for normal operation and fault detection.
- Five operating states: `Accelerate`, `Decelerate`, `Hard_Braking`, `Stop`, and `DoNothing`.
- User-defined following distance, saved distance history, and default distance selection.
- Fault recovery timer and persistent-fault notification.
- Discrete vehicle dynamics and closed-loop distance feedback.
- PD-based acceleration control using distance error and relative velocity.
- Emergency braking based on closing speed and estimated braking distance.
- Collision detection and simulation monitoring.

## System Architecture

```mermaid
flowchart TD
    A[User inputs and fault signal] --> B[Stateflow supervisor]
    B --> C[Distance management and PD control]
    C --> D[Operating mode and braking logic]
    D --> E[Vehicle velocity integrator]
    E --> F[Relative velocity: V2 minus V1]
    G[Lead vehicle velocity] --> F
    F --> H[Distance integrator]
    H --> B
    E --> B
    G --> B
    H --> I[Collision detection]
    B --> J[Mode and fault notification]
```

The Stateflow chart contains two parallel regions: `RegularSystem` and `FaultDetectionSystem`. The regular system manages cruise activation, target distance and acceleration commands. The fault detection system monitors faults and issues a notification when a fault persists beyond the configured timeout.

## Control Strategy

The baseline controller uses fixed acceleration commands selected according to distance. The enhanced controller uses a PD law with relative velocity feedback:

```text
DistanceError = DistanceMeasurd - TargetDistance
RelativeVelocity = V2 - V1
PD_Acceleration = Kp * DistanceError + Kd * RelativeVelocity
Acceleration = max(-5, min(2, PD_Acceleration))
```

Emergency braking overrides normal PD control when the measured gap is critically small or the estimated safe braking distance is reached.

```text
ClosingSpeed = max(V1 - V2, 0)
BrakingDistance = ClosingSpeed^2 / (2 * MaxEmergencyBrake)
SafeBrakingDistance = BrakingDistance + ClosingSpeed * ReactionTime + SafetyMargin
```

`ReactionTime` is a predictive safety allowance, not a modeled actuator delay.

### Vehicle Dynamics

The discrete vehicle model uses forward Euler integration:

```text
V1[k+1] = max(0, V1[k] + Acceleration[k] * Ts)
d[k+1]  = d[k] + (V2[k] - V1[k]) * Ts
```

Internal calculations use SI units (m, m/s, m/s²). Displayed vehicle speeds can be converted to km/h by multiplying by 3.6. Collision detection is triggered when the modeled distance is zero or negative.

### Operating Modes

| Mode | Enum value | Enhanced controller action |
| --- | ---: | --- |
| `DoNothing` | 0 | Zero acceleration within the acceleration deadband, or when cruise is inactive |
| `Accelerate` | 1 | Positive PD acceleration |
| `Decelerate` | 2 | Negative PD acceleration |
| `Hard_Braking` | 3 | Strong braking at −5 m/s² |
| `Stop` | 4 | Emergency braking override |

`Hard_Braking` is an extension of the four enumeration modes specified in the original lab.

## Simulation Parameters

| Parameter | Value |
| --- | ---: |
| Initial ego vehicle speed | 100 km/h |
| Lead vehicle speed | 50 km/h |
| Original initial distance | 10 m |
| Additional test distance | 40 m |
| Example user-defined distance | 15 m |
| Default target distance | 12.5 m |
| Sample time | 0.01 s |
| Proportional gain, Kp | 0.2 s⁻² |
| Derivative gain, Kd | 0.9 s⁻¹ |
| Normal acceleration limits | −5 to +2 m/s² |
| Emergency braking in observed PD tests | −9 m/s² |
| Proposed emergency braking refinement | −12 m/s² |
| Safety margin | 1.5 m |
| Proposed predictive reaction allowance | 0.1 s |
| Fault timeout | 5 s |

The controller gains, default distance, braking limits, sample time, and fault timeout are design assumptions rather than measured vehicle parameters.


