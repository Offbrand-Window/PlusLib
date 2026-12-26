# PlusLib API reference

Use `#include "pluslib/api.hpp"` in new projects. Existing LemLib examples that include `"lemlib/api.hpp"` and use `lemlib::` still work in PlusLib. The PlusLib header defines `pluslib::` as an alias of that same namespace, so `pluslib::Chassis` and `lemlib::Chassis` are the same type.

| What you need | Where to look |
| --- | --- |
| Follow coordinates or set a speed/option for one waypoint | [Chassis: coordinate paths and overrides](chassis.md#coordinate-paths-and-per-waypoint-options) |
| Set a heading at some poses and calculate it at others | [Chassis: pose paths](chassis.md#pose-paths-and-natural-headings) and [Pose: natural heading](odom.md#natural-heading) |
| Drive a signed distance or hold a straight heading | [Chassis: heading lock and signed distance](chassis.md#straight-line-heading-lock-and-signed-distance) |
| Change PID gains by movement size or error | [Utilities: gain schedules](utils.md#gain-schedules) and [chassis controller settings](chassis.md#controller-settings-and-optional-gain-schedules) |

```{toctree}
:maxdepth: 3
./chassis.md
./odom.md
./utils.md
./pluslib.md
```
