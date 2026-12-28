# PlusLib Extensions

Extend PlusLib with independent packages. The core library continues to work without any extensions or additional hardware. Installing an extension does not activate it or change your robot code; include its header and use its API only when you want that feature.

- [Browse the dedicated extension documentation](https://offbrand-window.github.io/PlusLib-Extensions/) for the catalog, CLI setup, compatibility, and examples.
- [View the extension source repository](https://github.com/Offbrand-Window/PlusLib-Extensions) to contribute or report issues.

## Discover and install

Start with a backed-up VEX V5 PROS project containing the [published PlusLib template](./download.md). Follow the [marketplace CLI setup](https://offbrand-window.github.io/PlusLib-Extensions/) to install the optional `pluslib-extensions` command, which requires Python 3.9 or newer. Open the PROS integrated terminal in your robot project so the PROS CLI is on your PATH.

```sh
pluslib-extensions list
pluslib-extensions info auto-grab
pluslib-extensions install auto-grab
pluslib-extensions installed
```

`list` shows the catalog and `info` shows the pinned template version, supported PlusLib versions and PROS kernels, header and release checksum. Check your installed versions against these requirements before installing an extension; the CLI does not upgrade or replace PlusLib. The original packages target the published PlusLib 0.2.1 release with PROS kernels 4.2.1 and 4.2.2. Check `info` for newer version support.

The `install` command downloads and verifies the selected release archive and applies its separate PROS template. `installed` shows which extensions are already in the project. Use `--project "/path/to/robot"` on `list`, `install`, `installed` and `remove` if running them outside the robot project's directory.

## Current packages

| Extension | Marketplace ID | Header | Purpose |
| --- | --- | --- | --- |
| AutoGrab | `auto-grab` | `pluslib_extensions/auto_grab.hpp` | Trigger a grab request from repeated valid distance samples; your code controls the mechanism. |
| LiftCalibration | `lift-calibration` | `pluslib_extensions/lift_calibration.hpp` | Map valid distance readings to a calibrated linear height; it does not drive the lift. |

Install either package by its ID. Neither requires the other. See the [extension documentation](https://offbrand-window.github.io/PlusLib-Extensions/) for their API examples. The extension namespace is `pluslib_extensions::`, separate from the core `pluslib::` namespace. Rebuild the robot project with `pros make` after adding your own extension calls.

## Remove an extension

First remove any includes and calls that depend on the extension, then run:

```sh
pluslib-extensions remove auto-grab
pros make clean
pros make
```

This removes only that optional template. The core PlusLib template and other extensions remain installed.

## Install manually with PROS

If you prefer the original PROS fetch-and-apply workflow instead of the marketplace CLI, check the version requirements and SHA-256 on the [extension documentation](https://offbrand-window.github.io/PlusLib-Extensions/), then download the exact release ZIP for the package you want. Do not use GitHub's source-code archives.

- [AutoGrab 0.1.0 template ZIP](https://github.com/Offbrand-Window/PlusLib-Extensions/releases/download/auto-grab-v0.1.0/PlusLibExtAutoGrab%400.1.0.zip)
- [LiftCalibration 0.1.0 template ZIP](https://github.com/Offbrand-Window/PlusLib-Extensions/releases/download/lift-calibration-v0.1.0/PlusLibExtLiftCalibration%400.1.0.zip)

For example, from your robot project's PROS terminal:

```sh
pros c fetch "/path/to/PlusLibExtAutoGrab@0.1.0.zip"
pros c apply PlusLibExtAutoGrab@0.1.0 --no-download --no-upgrade
pros make
```

Substitute `PlusLibExtLiftCalibration@0.1.0` and its ZIP if you want only the lift helper. To remove the manually installed AutoGrab template, remove your extension-dependent includes and calls, then run:

```sh
pros c uninstall PlusLibExtAutoGrab@0.1.0
pros make clean
pros make
```

Use the corresponding template name for LiftCalibration. Note that `pros c uninstall` removes a template from a project, while `pros c remove` removes a depot. To install or update the core library itself, use the [core installation guide](./download.md).

## Contribute

General-purpose motion algorithms belong in PlusLib. Specialized mechanism features or competition-specific helpers should be proposed as independent optional packages in the [PlusLib Extensions repository](https://github.com/Offbrand-Window/PlusLib-Extensions).
