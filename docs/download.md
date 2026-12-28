# Install PlusLib

**Migrating from LemLib?** Back up your project, record the installed LemLib template version, and remove it with `pros c remove LemLib`. Do not install both templates in the same project: they share headers and native symbols.

For the 0.4.0 source build, see [advanced autonomy and replay](./advanced-autonomy.md) and [distance-sensor setup](./distance-sensors.md).

For the published 0.2.1 release, download the [compiled PlusLib template](https://github.com/Offbrand-Window/PlusLib/releases/download/v0.2.1/PlusLib%400.2.1.zip), not the GitHub source archive. In a V5 PROS 4.2.1 or 4.2.2 project, open the PROS integrated terminal and run:

```sh
pros c fetch "/path/to/PlusLib@0.2.1.zip"
pros c apply PlusLib@0.2.1
pros make
```

Replace `/path/to/` with the location where you saved the ZIP. For a depot install instead, use the [PlusLib depot instructions](https://github.com/Offbrand-Window/PlusLib#optional-install-from-the-versioned-depot).

Rebuild all code that uses the headers. Existing LemLib 0.5.6 examples can keep `#include "lemlib/api.hpp"` and the `lemlib::` namespace. In new code, use `#include "pluslib/api.hpp"` and `pluslib::`.

Next, [download the annotated main.cpp](./example-main.md) for a fresh practice project, or [configure a chassis](./tutorials/2_configuration.md) in your own code.
