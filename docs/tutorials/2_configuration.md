# 2 - Configuration

```{tip}
For a complete fixed-gain setup, see the [final configuration](#final-configuration). If your robot needs different gains at different distances, see [Add a gain schedule](#add-a-gain-schedule).
```

## Introduction

Now that PlusLib has been installed, we need to configure it before we can start using it. Most mistakes happen during configuration, so pay close attention to the instructions.

## Drivetrain

First, we need to configure the motors on our drivetrain. Each motor has 3 properties: the port it's connected to, whether it's reversed or not, and what cartridge is installed (AKA gearbox).

```{important}
Left and right refer to the robot’s point of view.
```

Let's start off by identifying the motors on the robot. We need to figure out what ports they are connected to. This can be done by entering the devices menu on the brain, and observing what port disappears when you unplug a motor. Record what motor is connected to what port. Now, instantiate the motor objects:

```{important}
Motors should be created outside of a function, near the top of the file.
```

```cpp
pros::MotorGroup left_motor_group({1, 2, 3}); // left motors on ports 1, 2, 3
pros::MotorGroup right_motor_group({4, 5, 6}); // right motors on ports 4, 5, 6
```

```{tip}
Add `#include "pluslib/api.hpp"` at the top of your source file to use the `pluslib::` types in this tutorial.
```

Now, we need to determine which way the motors spin when we apply a positive voltage. This can be done by moving the motor through the devices menu on the brain screen and observing how the drive wheels move. See the table below to determine whether a motor is reversed or not:

```{important}
This needs to be done for all motors on the drivetrain
```

|                   | **Clockwise**         | **Counter-Clockwise** |
| ----------------- | --------------------- | --------------------- |
|    **Left**       | Reversed              | Forwards              |
|    **Right**      | Forwards              | Reversed              |

Now, let's update our configuration. If a motor is reversed, it has a negative port. If its forwards (not reversed), it has a positive port:

```cpp
pros::MotorGroup left_motor_group({-1, 2, -3}); // left motors on ports 1 (reversed), 2 (forwards), and 3 (reversed)
pros::MotorGroup right_motor_group({4, -5, 6}); // right motors on ports 4 (forwards), 5 (reversed), and 6 (forwards)
```

Now, we need to specify what cartridge is used by every motor. The cartridge can be checked by looking at the area below the shaft of the motor. A motor can have one of three cartridges:

|          **Color**         |         **RPM**         | **Code Representation**     |
| -------------------------- | ----------------------- | --------------------------- | 
| **Red**                    |           100           | `pros::MotorGearset::red`   |
| **Green**                  |           200           | `pros::MotorGearset::green` |
| **Blue**                   |           600           | `pros::MotorGearset::blue`  |

We need to specify the cartridge configuration in code as well:

```cpp
pros::MotorGroup left_motor_group({-1, 2, -3}, pros::MotorGearset::blue); // left motors use 600 RPM cartridges
pros::MotorGroup right_motor_group({4, -5, 6}, pros::MotorGearset::blue); // right motors use 600 RPM cartridges
```

Now that our motors are fully configured, we need to pass them to PlusLib. We can do this through a helper class: `Drivetrain`. It needs the following information:
 - Left motor group
 - Right motor group
 - track width
 - wheel diameter
 - drivetrain RPM
 - horizontal drift

### Track Width

Track width is the distance between the left side and right sides of the drivetrain. Specifically, from the middle of the wheels. Track width is shown in the diagram below:

```{image} ../assets/2_configuration/track_width.png
:width: 400
:align: center
```

Record the track width, we'll need it soon.

### Drivetrain Wheel Diameter

This one should be self-explanatory. It's the diameter of the wheels on your drivetrain. The diameter on the wheels are actually slightly different than the diameter advertised by Vex (and, as is typical of Vex, this is not documented anywhere). For that reason, PlusLib includes constants for all the different wheels, as follows:

```{note}
If, for whatever reason, you want a custom wheel size: you can input a number instead of a constant
```

| **Wheel Type**     | **Actual Size** | **PlusLib Constant**               |
| ------------------ | --------------- | --------------------------------- |
| New 2"             | 2.125           | `pluslib::Omniwheel::NEW_2`        |
| New 2.75"          | 2.75            | `pluslib::Omniwheel::NEW_275`      |
| Old 2.75"          | 2.75            | `pluslib::Omniwheel::OLD_275`      |
| Half-Cut New 2.75" | 2.744           | `pluslib::Omniwheel::NEW_275_HALF` |
| Half-Cut Old 2.75" | 2.74            | `pluslib::Omniwheel::OLD_275_HALF` |
| New 3.25"          | 3.25            | `pluslib::Omniwheel::NEW_325`      |
| Old 3.25"          | 3.25            | `pluslib::Omniwheel::OLD_325`      |
| Half-Cut New 3.25" | 3.246           | `pluslib::Omniwheel::NEW_325_HALF` |
| Half-Cut Old 3.25" | 3.246           | `pluslib::Omniwheel::OLD_325_HALF` |
| New 4"             | 4.00            | `pluslib::Omniwheel::NEW_4`        |
| Old 4"             | 4.18            | `pluslib::Omniwheel::OLD_4`        |
| Half-Cut New 4"    | 3.995           | `pluslib::Omniwheel::NEW_4_HALF`   |
| Half-Cut Old 4"    | 4.175           | `pluslib::Omniwheel::OLD_4_HALF`   |

Record the wheel diameter, we'll need it soon.

### Drivetrain RPM

Enter the nominal wheel RPM after any external gearing. In this example, 600 RPM motors drive the wheels through a 36-tooth driving gear and a 60-tooth driven gear (600 × 36 / 60 = 360 RPM). Both sides must use the same drive ratio.

### Horizontal Drift

Don't worry about horizontal drift, we'll cover it in the tuning tutorial. For now, just set it to 2.

### Configuration

We now have all the necessary information to configure the drivetrain. We will use the `Drivetrain` class to store this info, see the example below:

```{important}
This needs to be created after the motors and motor groups have been created, and has to be outside of a function
```

```cpp
// drivetrain settings
pluslib::Drivetrain drivetrain(&left_motor_group, // left motor group
                              &right_motor_group, // right motor group
                              10, // 10 inch track width
                              pluslib::Omniwheel::NEW_4, // using new 4" omnis
                              360, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);
```
## Odometry

Odometry is the algorithm that tracks the robots position. It does this through internal motors encoders (IME) and/or tracking wheels and/or V5 Inertial Sensors (IMU). We need to configure these sensors so PlusLib can interact with them

Optional: in the 0.3.0 source build, [distance-sensor wall localization](../distance-sensors.md) can correct drift using wall resets or an extended Kalman filter. No distance sensors or changes to your existing odometry configuration are required unless you enable it.

### IMU

For the IMU, all we need to do is find the port it is connected to. Enter the devices menu on the brain screen, and see what port the IMU is connected to. See the example below for creating the IMU in code:

```cpp
// create an imu on port 10
pros::Imu imu(10);
```

### Tracking Wheels

```{important}
Vertical tracking wheels are parallel with the wheels on the drivetrain. Horizontal tracking wheels are perpendicular to the wheels on the drivetrain.
```

Tracking wheels are independent wheels that have an encoder attached to them. See the image below:

```{image} ../assets/2_configuration/tracking_wheel.png
:width: 400
:align: center
```

PlusLib can work on any tracking setup, but some setups perform much better than others. See the table below:

#### Heading Tracking

| Recommended | Acceptable                  | Not Recommended   |
| ----------- | --------------------------- | ----------------- |
| 1x IMU      | 2x parallel tracking wheels | IMEs              |

#### Lateral Position Tracking

There are more possible configs for lateral position tracking. Let's start with the recommended vertical tracking:

| Recommended                | Acceptable |
| -------------------------- | ---------- |
| 1x vertical tracking wheel | IMEs       |

Recommended horizontal tracking:

| Recommended                  | Acceptable      | Not Recommended           |
| ---------------------------- | --------------- | ------------------------- |
| 1x horizontal tracking wheel | traction wheels | Omniwheel-only drivetrain |

It's recommended to use a horizontal tracking wheel even you have traction wheels, since even with traction wheels the robot can still slide horizontally slightly. It is strongly recommended to use a horizontal tracking wheel if your drivetrain only uses omniwheels, since the robot can drift horizontally a lot.

```{tip}
The optimal tracking setup is 1x IMU, 1x vertical tracking wheel, 1x horizontal tracking wheel
```

#### Encoders

```{note}
If you are not using tracking wheels, you can skip this part
```

Tracking wheels can use either an [Optical Shaft Encoder](https://www.vexrobotics.com/276-2156.html), or a [V5 Rotation Sensor](https://www.vexrobotics.com/276-6050.html). In our testing, there was no difference in accuracy. Use whatever is most convenient.

Tracking wheels require encoders, and encoders have 2 properties we need to know: the port(s) they are connected to, and whether they should be reversed or not.

First, we need to create the encoders. The process is different for the 2 different sensors:

##### Optical Shaft Encoder

```{important}
The optical shaft encoder uses 2 ADI (tri-port) ports. However, there are only a few valid port combinations, they are as follows:
('A', 'B'); ('C', 'D'); ('E', 'F'); ('G', 'H')
```


```cpp
// create an optical shaft encoder connected to ports 'A' and 'B'
pros::adi::Encoder adi_encoder('A', 'B');
```

##### V5 Rotation Sensor

The V5 rotation sensor, for this purpose, is identical to the optical shaft encoder. The difference is that it uses a V5 smart port, not ADI ports. See the example below:

```cpp
// create a v5 rotation sensor on port 20
pros::Rotation rotation_sensor(20);
```

##### Determining Reversal

Next, we need to determine if the encoders are reversed or not. We will determine this by printing their values to the brain screen. The examples below use `pros::lcd` to print the readings. If the brain screen stays blank on PROS 4, install the optional display library with `pros c install liblvgl` and rebuild your project.

```{important}
remove the while loop in initialize after you have determined whether the tracking wheels should be reversed or not
```

```cpp
// replace 'A', 'B', with the ports the sensor is connected to
pros::adi::Encoder vertical_encoder('A', 'B');
// replace 20 with the port the rotation sensor is connected to
pros::Rotation horizontal_sensor(20);

// this runs at the start of the program
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    while (true) { // infinite loop
        // print measurements from the adi encoder
        pros::lcd::print(0, "ADI Encoder: %i", vertical_encoder.get_value());
        // print measurements from the rotation sensor
        pros::lcd::print(1, "Rotation Sensor: %i", horizontal_sensor.get_position());
        pros::delay(10); // delay to save resources. DO NOT REMOVE
    }
}
```

```{tip}
if the sensors readings are not changing or show very large numbers (>1000000), you've likely specified the wrong ports for the sensors
```

Use the snippet in your program and run it. When you push the robot forwards, the measured position of the vertical encoder(s) should increase. If they decrease, the sensor(s) needs to be reversed. When you push the robot to the right (relative to the robot), the position measured by horizontal encoders should increase. If they decrease, the sensor(s) needs to be reversed.

To reverse an ADI Encoder, simply pass `true` to the encoder constructors after the ports. For a rotation sensor, make the port number negative as with motors. See the example below:

```cpp
// reversed ADI Encoder
pros::adi::Encoder adi_encoder('A', 'B', true);
// reversed rotation sensor
pros::Rotation rotation_sensor(-20);
```

#### Offsets

Now that we have the encoders configured, we need to determine the offset of the tracking wheels. The offset of the tracking wheel is equal to the length of the line perpendicular to it that ends at the tracking center. To help us understand, let's take a look at the diagram below:

```{image} ../assets/2_configuration/tracking_wheel_distance.png
:align: center
```

In the diagram, there are 3 tracking wheels: one vertical tracking wheel on the left with an offset of 4.6", one vertical tracking wheel on the right with an offset of 1.7", and one horizontal tracking wheel at the back with an offset of 4.5"

The offset of a tracking wheel can be positive or negative, depending on whether its a vertical or horizontal wheel and where it is relative to the tracking center. See the tables below:

##### Vertical Tracking Wheel

| Position | Sign |
| -------- | ---- |
| Left     | -    |
| Right    | +    |

##### Horizontal Tracking Wheel

| Position | Sign |
| -------- | ---- |
| Back     | -    |
| Front    | +    |

#### Tracking Wheel Diameter

As said previously, the marketed diameter of wheels do not match their actual diameter. See the "Wheel Diameter" section in the "Drivetrain" tutorial for more info.

#### Gear Ratio

Users may wish to gear their tracking wheels. Contrary to what you'd expect, its not done to increase the precision of the sensor. Instead, tracking wheels may be geared to make them thinner. The gear ratio is equal to the teeth of the driven gear divided by the teeth of the driving gear. If you don't gear the tracking wheel, set the gear ratio to 1.

#### Tracking Wheel Config

Now that we know all the properties of the tracking wheel, we can initialize our tracking wheels in code:

```cpp
// horizontal tracking wheel encoder
pros::Rotation horizontal_encoder(20);
// vertical tracking wheel encoder
pros::adi::Encoder vertical_encoder('C', 'D', true);
// horizontal tracking wheel
pluslib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, pluslib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel
pluslib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, pluslib::Omniwheel::NEW_275, -2.5);
```

### Odometry Config

Now that we have configured all the sensors, we can pass them to PlusLib using `OdomSensors`.

```cpp
pluslib::OdomSensors sensors(&vertical_tracking_wheel, // first vertical tracking wheel
                            nullptr, // no second vertical tracking wheel
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);
```

## PIDs

Start with two fixed-gain controllers. The first three arguments set kP, kI and kD. Leave the other settings in place while you [tune the controllers](4_pid_tuning.md):

```cpp
// lateral PID controller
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

// angular PID controller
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

### Add a gain schedule

The nine arguments above are enough for a fixed PID. To use a different set of gains for short and long drives, give the **lateral** controller a table as its optional tenth argument. Replace its declaration above with this example; don't declare a second controller of the same name.

```cpp
// Each row is {distance in inches, kP, kI, kD}.
// Example numbers only. Use gains measured on your own drivetrain.
pluslib::GainSchedule driveGains({
    {12, 10, 0, 3},
    {36,  8, 0, 5}
}, pluslib::GainScheduleMode::MotionSetpoint);

pluslib::ControllerSettings lateral_controller(
    10, 0, 3,          // fixed gains, used if the table is disabled
    3, 1, 100, 3, 500, // same windup and exit settings as above
    20, driveGains     // slew, then the optional schedule
);
```

For a 24-inch straight drive, the starting distance is halfway between 12 and 36, so PlusLib selects **kP = 9, kI = 0, kD = 4**. `MotionSetpoint` keeps those gains for that drive. To return to the original fixed PID, remove `, driveGains` from the call, leaving `20` as the last argument. You can then delete the unused table.

The angular controller is independent: leave it unchanged for fixed gains, or pass a separate table in **degrees** after its slew argument. In either case, construct the controller settings before the chassis so the chassis gets the configuration you intended. No changes to motor ports, tracking wheels, or individual motion calls are needed. See [PID tuning](4_pid_tuning.md#optional-gain-scheduling) for choosing the mode and testing the table.

## Final Configuration

Now we have all the necessary information to configure PlusLib. See the code block below. Replace the example ports, dimensions, gearing, sensor offsets, and controller gains with your robot’s actual configuration:

```cpp
#include "main.h"
#include "pluslib/api.hpp"

// left motor group
pros::MotorGroup left_motor_group({-1, 2, -3}, pros::MotorGearset::blue);
// right motor group
pros::MotorGroup right_motor_group({4, -5, 6}, pros::MotorGearset::blue);

// drivetrain settings
pluslib::Drivetrain drivetrain(&left_motor_group, // left motor group
                              &right_motor_group, // right motor group
                              10, // 10 inch track width
                              pluslib::Omniwheel::NEW_4, // using new 4" omnis
                              360, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);

// imu
pros::Imu imu(10);
// horizontal tracking wheel encoder
pros::Rotation horizontal_encoder(20);
// vertical tracking wheel encoder
pros::adi::Encoder vertical_encoder('C', 'D', true);
// horizontal tracking wheel
pluslib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, pluslib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel
pluslib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, pluslib::Omniwheel::NEW_275, -2.5);

// odometry settings
pluslib::OdomSensors sensors(&vertical_tracking_wheel, // first vertical tracking wheel
                            nullptr, // no second vertical tracking wheel
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// lateral PID controller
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

// angular PID controller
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

// create the chassis
pluslib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

// initialize function. Runs on program startup
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // delay to save resources
            pros::delay(20);
        }
    });
}
```

## Conclusion

You have now configured PlusLib! We'll cover driver control next.
