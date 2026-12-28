# Contributing to PlusLib

Report bugs in [PlusLib issues](https://github.com/Offbrand-Window/PlusLib/issues) and submit changes as [pull requests](https://github.com/Offbrand-Window/PlusLib/pulls). For motion changes, describe what happens on the robot, the inputs that trigger it, and how you tested the change.

## What belongs in the core library

New core capabilities must be general-purpose motion algorithms, such as path following, motion control, or odometry, that can be used across different robots and competitions. Game-specific routines, robot-specific mechanisms, and specialized mechanism helpers belong in independently installable [PlusLib Extensions](https://github.com/Offbrand-Window/PlusLib-Extensions) packages instead. Core PlusLib must never require an extension. Send extension feature proposals to that repository; fixes, tests and documentation for the core library are still welcome here.

## New features must be optional

Every new capability must be opt-in. Existing robot projects must continue to build and work without changing their existing calls, configuration, hardware or dependencies. Keep legacy headers, namespaces and APIs working; new parameters must have backward-compatible defaults or use separate APIs. Do not activate new motion behavior, sensor reads or mechanism actions unless the user explicitly enables them. Fixes to existing behavior should be explained separately.

Before merging, demonstrate that the original behavior still passes when the feature is not enabled, and test the new behavior when enabled (including invalid settings and disabling it where applicable). Document how to enable, configure and leave it disabled. Do not replace published release files or change the stable depot as part of a feature PR; those changes belong to an approved release.

## Review checklist

- **Code:** Run the [developer tests](https://github.com/Offbrand-Window/PlusLib#developer-tests). If a change affects public headers or the template, also run the consumer build check linked there.
- **Documentation:** Update the guide or API entry alongside the code. Check the rendered Sphinx page, its links and its examples.
- **Attribution:** Preserve copyright and license notices when adapting code or documentation; see the [PlusLib attribution notice](./about.md).
