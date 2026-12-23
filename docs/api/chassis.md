# PlusLib chassis API

## Chassis

Use `pluslib::Chassis` to configure the drivetrain and command motion.

```{doxygenclass} lemlib::Chassis
:members:
```

For waypoint paths, heading lock and signed distance drives, see the [PlusLib movement calls](pluslib.md).

## Movement Options

```{doxygenstruct} lemlib::TurnToPointParams
:members:
```

```{doxygenstruct} lemlib::TurnToHeadingParams
:members:
```

```{doxygenstruct} lemlib::SwingToPointParams
:members:
```

```{doxygenstruct} lemlib::SwingToHeadingParams
:members:
```

```{doxygenstruct} lemlib::MoveToPoseParams
:members:
```

```{doxygenstruct} lemlib::MoveToPointParams
:members:
```

## Builder Classes

```{doxygenclass} lemlib::TrackingWheel
:members:
```

```{doxygenclass} lemlib::OdomSensors
:members:
```

```{doxygennamespace} lemlib::Omniwheel
```

```{doxygenclass} lemlib::Drivetrain
:members:
```

```{doxygenclass} lemlib::ControllerSettings
:members:
```

```{doxygenclass} lemlib::ExitCondition
:members:
```

```{doxygenclass} lemlib::DriveCurve
:members:
```

```{doxygenclass} lemlib::ExpoDriveCurve
:members:
```
