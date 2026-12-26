# PlusLib Documentation

- [Install PlusLib](./download.md) in a V5 PROS project.
- [Download the annotated main.cpp](./example-main.md) for a complete practice-project example.
- [Configure your chassis](./tutorials/2_configuration.md) with your drivetrain, sensors and wheel measurements.
- [Tune your PID controllers](./tutorials/4_pid_tuning.md) before testing autonomous motion.
- [Set options at individual waypoints](./pluslib-motions.md#override-options-for-one-waypoint) or [let PlusLib choose a heading](./pluslib-motions.md#choose-a-natural-heading).
- [Browse the API reference](./api/index.md) for types, parameters and examples.

**Existing projects:** LemLib 0.5.6 examples work with PlusLib. You can keep your `lemlib/...` headers and `lemlib::` names. For new code, use `#include "pluslib/api.hpp"` and `pluslib::`.

```{toctree}
:hidden:
:maxdepth: 2
:caption: Home

self
./about
./download
./contribute
./support
```


```{toctree}
:maxdepth: 2
:caption: Motion and control

./pluslib-motions
./gain-scheduling
```

```{toctree}
:hidden:
:maxdepth: 2
:caption: Tutorials

./tutorials/1_getting_started.md
./example-main
./tutorials/2_configuration.md
./tutorials/3_driver_control.md
./tutorials/4_pid_tuning.md
./tutorials/5_angular_motion.md
./tutorials/6_lateral_motion.md
./tutorials/7_pure_pursuit.md
./tutorials/8_motion_chaining.md
```

```{toctree}
:hidden:
:maxdepth: -1
:caption: Reference

./api/index
```


