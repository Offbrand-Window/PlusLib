# 4 - PID Tuning

```{tip}
For a complete PlusLib setup, see the [final configuration](2_configuration.md#final-configuration) in the previous tutorials. For a robot with working fixed gains, skip to [optional gain scheduling](#optional-gain-scheduling) or [tuning with PlusTune](#tuning-with-plustune).
```

## Introduction

PIDs are used in the majority of motion algorithms in PlusLib. The PlusLib chassis uses two PID controllers: one for lateral motion and one for angular motion. This tutorial will focus on tuning those PIDs.

## What is a PID?

```{seealso}
If you are not familiar with PID, check out the [BLRS Wiki](https://wiki.purduesigbots.com/software/control-algorithms/pid-controller)
```

A PID is a controller. It controls a mechanism. It takes a numerical input, and returns a numerical output. The numerical input is a measurement from a sensor, and the numerical output is the power for an actuator (e.g a motor).

## Tuning a PID

Tune one controller at a time and keep a copy of its last working gains. Start with fixed gains: a table is only useful if you can show which moves need different gains.


## Angular PID

Here is the PID settings we copy/pasted earlier:

```cpp
pluslib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);
```

### Angular kP and kD

kP and kD is the most important settings, they are responsible for the majority of the movement. To tune them, we will start by disabling all other settings:

```cpp
pluslib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in degrees
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in degrees
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);
```

We will use `Chassis::turnToHeading` to tune the angular controller:

```cpp
void autonomous() {
    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    // turn to face heading 90 with a very long timeout
    chassis.turnToHeading(90, 100000);
}
```

To tune the PID, use this flowchart. Repeat until no amount of kD stops the robot from oscillating: 

```{image} ../assets/4_pid_tuning/pd_tuning_flowchart.png
```

### Angular kI and Anti-Windup Range

```{caution}
kI should only be used as a last resort, when kP and kD can't be tuned to a satisfactory degree, which is rare
```

```{important}
This needs to be done **after** tuning kP and kD
```

```{important}
All gains other than kP and kD should be disabled while tuning kI
```

```{note}
angular steady-state error is the difference between the actual heading and target heading after the robot stops turning
```

kI is the integral gain. It's used to correct steady-state error. This is usually used in velocity controllers and not positional controllers, but in some cases it is necessary for positional controllers.

First, we need to determine the range of steady-state error after a motion. To do that, record the average steady-state error. To record the average steady state error, move the robot in motions between 10 degrees and 180 degrees and record the average steady-state error. Then increase that by 50%. This is the anti-windup range. Enter the new anti-windup range into the settings. But what is an anti-windup range? An anti-windup range is a range where the integral component of the controller can be increased. If error is outside of this range, integral will be set to 0. This is to prevent overshooting the target for long motions.

Now that we have the anti-windup range, we need to tune kI. Repeat the procedure below until satisfied:

```{image} ../assets/4_pid_tuning/i_tuning_flowchart.png
```

When the procedure has been completed, enter your new kI gain.

### Angular Slew

```{caution}
It is extremely rare that angular acceleration needs to be limited. Skip this section unless you know what you are doing
```

Slew is used to limit angular acceleration. There aren't really any situations where this is necessary except for extreme circumstances. For example: a 70lbs VEXU robot that will quickly burn out its motors if it accelerates too quickly.

A slew of `0` disables acceleration limiting. Higher values allow the robot to accelerate faster. For example, a value of `127` will allow the robot to accelerate to max velocity from rest in 10ms.

Since there is no use case for angular acceleration limiting except in extreme situations, this document will not cover tuning angular slew.

## Lateral PID

Here is the PID settings we copy/pasted earlier:

```cpp
pluslib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);
```

### Lateral kP and kD

kP and kD is the most important settings, they are responsible for the majority of the movement. To tune them, we will start by disabling all other settings:

```cpp
pluslib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);
```

To tune the PID, use this flowchart. Repeat until no amount of kD stops the robot from oscillating:

```{image} ../assets/4_pid_tuning/pd_tuning_flowchart.png
```

When this process is finished, use the found values in the settings and restore the disabled gains:

```cpp
pluslib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);
```

### Lateral kI and Anti-Windup Range

```{caution}
kI should only be used as a last resort, when kP and kD can't be tuned to a satisfactory degree, which is rare
```

```{important}
This needs to be done **after** tuning kP and kD
```

```{important}
All gains other than kP and kD should be disabled while tuning kI
```

```{note}
steady-state error is the distance between the robot and the target after the robot stops moving
```

kI is the integral gain. It's used to correct steady-state error. This is usually used in velocity controllers and not positional controllers, but in some cases it is necessary for positional controllers.

First, we need to determine the range of steady-state error after a motion. To do that, record the average steady-state error. To record the average steady state error, move the robot in motions between 5" and 48" and record the average steady-state error. Then increase that by 50%. This is the anti-windup range. Enter the new anti-windup range into the settings. But what is an anti-windup range? An anti-windup range is a range where the integral component of the controller can be increased. If error is outside of this range, integral will be set to 0. This is to prevent overshooting the target for long motions.

Now that we have the anti-windup range, we need to tune kI. Repeat the procedure below until satisfied:

```{image} ../assets/4_pid_tuning/i_tuning_flowchart.png
```

When the procedure has been completed, enter your new kI gain.

### Lateral Slew

```{note}
Tuning slew is optional. It's generally only used when using IMEs for tracking or when a robot tips easily
```

```{important}
Tuning slew should be done **after** tuning kP and kD
```

Slew limits how fast the robot can accelerate. This is useful when you are using internal motor encoders for position tracking, or if your robot tips easily.

A slew value of 0 disables it. Higher slew values let the robot accelerate faster. For example, a slew of 127 will let the robot go from rest to full speed in 10ms. To tune slew, you first need to identify why you need to tune it in the first place.

#### Preventing Wheel Slippage

If you do not have a vertical tracking wheel, you should use slew to prevent wheel slipping. Wheel slipping needs to be prevented so the position tracking can remain accurate. To tune slew in this scenario, select a high value for slew: `127`. Then, use the code snippet below to move the robot 48" forwards (equivalent to 2 field tiles):

```cpp
void autonomous() {
     // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    // move 48" forwards
    chassis.moveToPoint(0, 48, 10000);
}
```

If you think the tracking could be more accurate, try decreasing slew and run the program again. Repeat until decreasing slew does not impact accuracy.

#### Preventing robot tipping

If you want to prevent the robot from tipping, you will need to tune slew. First, set slew to a high value: `127`. Then, use the code snippet below to move the robot 48" forwards (equivalent to 2 field tiles):

```cpp
void autonomous() {
     // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    // move 48" forwards
    chassis.moveToPoint(0, 48, 10000);
}
```

Decrease slew to make the robot tip less. Run the program again and decrease slew until the robot no longer tips.

## Exit Conditions

Exit conditions determine when motions will exit. Motions have 3 exit conditions: 

 * Timeout
 * Short timeout when the robot is within a certain range of the target
 * Very short timeout when the robot is within certain small range of the target

The main timeout is used in case something unexpected happens, like when the robot collides with another robot. This allows the autonomous to continue to the next motion where it can potentially recover.

The other 2 timeouts are used when the robot is close to the target. There is a longer timeout and a shorter timeout. For example: 

 * if the robot is within 5 inches of the target for 500ms, exit
 * if the robot is within 1 inch of the target for 100ms, exit

These exit conditions are tuned in the PID settings constructor. See the code example below: 

```cpp
pluslib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);
```

You have now tuned the PIDs!


## Optional gain scheduling

If a single PID settles well at all the distances you use, keep it. If the gains that work at 12 inches overshoot at 36 inches, tune those distances separately and put the results in a `GainSchedule`. Put measured distance or angle in the first column, **not** a field X/Y coordinate or an absolute heading. Install the schedule as the [tenth controller setting](2_configuration.md#add-a-gain-schedule).

| Mode | How gains are chosen | What happens on a 36-inch drive |
| --- | --- | --- |
| `MotionSetpoint` | Once from the starting magnitude of the motion or control phase. | The gains for 36 inches stay in use near the finish. Start here when comparing short and long moves. |
| `ErrorMagnitude` | On every update from the size of the **current PID error**, regardless of sign. | As error falls from 36 inches toward zero, the gains move through the smaller-error rows. Use this if approach and settling need different gains. |

Each row is `{magnitude, kP, kI, kD}`. Between two rows, PlusLib interpolates each gain in proportion to distance between them; outside the table it uses the nearest end row. In `ErrorMagnitude` mode, include a row at zero if you want to control the gains used as the motion settles. An empty or invalid table uses the controller's original gains. Setpoints must be unique, finite and nonnegative; gains must be finite.

**Tune and check a table:**

1. Pick two or three distances your robot actually uses. At each distance, tune with scheduling **off**. Repeat the move in both directions at the same speed cap. Record overshoot, time to settle, and final error for each set of gains.
2. Put the measured gains in the lateral schedule and choose `MotionSetpoint`. Test the same distances and a distance between each pair. Use a separate degree table for turns. Don't assume that longer moves always need higher gains.
3. Try `ErrorMagnitude` only if you want the gains to change *during* the move. Retest the whole approach, not just the endpoints. Compare with the fixed baseline under typical battery levels, payload and surface conditions. Remove the schedule if it does not improve repeatability.

The starting magnitude depends on the controller: a point or pose translation uses its initial distance, coordinate pursuit uses the length of the **continuous run**, and a locked drive uses the length of its straight leg. A [waypoint speed override](7_pure_pursuit.md) alone does not start a new run. A turn uses its initial directed angular error. Alignment and final pivots have their own angular phases; holding the line on a locked drive uses a zero-degree `MotionSetpoint`. The normal unlocked asset-based `follow` uses its stored velocity profile, not these PID gains.

### A PID for a mechanism

A standalone `pluslib::PID` doesn't drive a motor by itself. Supply its signed error each update. You can give it a schedule as the sixth constructor argument. Here the sensor measures degrees, so the table uses degrees too:

```cpp
pluslib::GainSchedule armGains({
    {10, 2, 0, 0.5f},
    {40, 3, 0, 0.8f}
}, pluslib::GainScheduleMode::MotionSetpoint);
pluslib::PID armPid(2, 0, 0.5f, 5, true, armGains);

void beginArmMove(float target, float measured) {
    armPid.reset(target - measured); // once per new target, not every update
}

float armCommand(float target, float measured) {
    return armPid.update(target - measured); // call at a consistent interval
}
```

Your mechanism code must limit the returned command and enforce its own travel limits before applying motor power. To disable the table, remove the last argument `, armGains` from the constructor. To disable it at runtime, call `armPid.setGainSchedule({})` with the controller inactive; changing the schedule resets PID state.

### Tuning with PlusTune

[PlusTune](https://offbrand-window.github.io/PlusTune/) can suggest fixed gains or a gain table. To use measured data, configure the [practice logger and USB capture](https://offbrand-window.github.io/PlusTune/telemetry.html), connect the computer by USB to the paired V5 Controller or directly to the Brain, and supervise the calibration move in a clear area. You can also import an existing capture. Fit the response, select **Drive** (inches) or **Turn** (degrees), and compare the simulated response against your baseline.

For fixed tuning, copy the exported kP, kI and kD into the first three `ControllerSettings` arguments. For a schedule, copy the exported rows **and mode** into the table and pass it as the tenth argument. Keep the other settings unchanged unless you intend to retune them. PlusTune simulates candidate gains; it does not install them or verify physical performance. Test them in supervised practice before relying on them. The [annotated starter](../example-main.md#connect-and-tune-with-plustune) shows where the export goes.
