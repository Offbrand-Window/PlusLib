# Consumer smoke test (V5 toolchain, not hardware)

In a PROS terminal with the ARM toolchain available, from the PlusLib repository:

```sh
pros make template
root="$PWD"
work="$(mktemp -d)"
# Isolate the PROS CLI's local configuration/depot from real robot projects.
mkdir -p "$work/home"
export HOME="$work/home"
pros c new-project "$work/robot" v5 4.2.1 --no-default-libs
pros c fetch "$root/PlusLib@0.2.0.zip"
cd "$work/robot"
pros c apply PlusLib@0.2.0
cp "$root/tests/install-smoke/main.cpp" src/main.cpp
pros make
```

This intentionally links real calls to the coordinate, pose, signed-distance, locked translation, asset-follow, and gain-scheduling APIs. The fixture does not create motors or command a physical robot and does not need to be uploaded. Run from a new temporary folder per build to avoid reusing a cached template with the same version.
