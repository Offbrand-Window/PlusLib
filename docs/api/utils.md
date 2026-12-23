# PlusLib utilities

## Timer

```{doxygenclass} lemlib::Timer
:members:
```

## PID

Use `pluslib::PID` for a mechanism that runs its own control loop. A gain schedule is optional: `pluslib::PID arm(2, 0, 0.7f);` uses fixed gains. See [standalone PID](../gain-scheduling.md#standalone-pid) for a scheduled example.

```{doxygenclass} lemlib::PID
:members:
```

## Misc

```{doxygenfunction} lemlib::slew
```

```{doxygenfunction} lemlib::radToDeg
```

```{doxygenfunction} lemlib::degToRad
```

```{doxygenfunction} lemlib::sanitizeAngle
```

```{doxygenfunction} lemlib::angleError
```

```{doxygenfunction} lemlib::avg
```

```{doxygenfunction} lemlib::ema
```

```{doxygenfunction} lemlib::getCurvature
```
