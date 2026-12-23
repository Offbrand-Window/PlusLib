# PlusLib API reference

Use `#include "pluslib/api.hpp"` in new projects. Existing LemLib examples that include `"lemlib/api.hpp"` and use `lemlib::` still work in PlusLib. The PlusLib header defines `pluslib::` as an alias of that same namespace, so `pluslib::Chassis` and `lemlib::Chassis` are the same type.

```{toctree}
:maxdepth: 3
./pluslib.md
./chassis.md
./odom.md
./utils.md
```
