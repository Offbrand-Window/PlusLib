# Contributing to PlusLib

Start with the [PlusLib contributor guide](../docs/contribute.md). Use the [PlusLib issue tracker](https://github.com/Offbrand-Window/PlusLib/issues) for public bugs, questions and feature requests. Search existing issues first, and do not post private information or sensitive security reports in public issues.

## Reporting an issue

Include the PlusLib, PROS kernel and PROS CLI versions, a minimal example, and what happened versus what you expected. For motion issues, include the chassis setup, starting pose, target and whether the behavior occurred on a robot or only in simulation. For an enhancement, explain what your robot should do and why the current API does not cover it.

## Submitting a change

Open a pull request against `main` in this repository. Follow the [pull request template](PULL_REQUEST_TEMPLATE.md) and include the relevant [developer tests](../README.md#developer-tests). Update the [tutorials](../docs/tutorials/) or [API reference](../docs/api/) when a public call or its behavior changes. Keep existing copyright and license notices.

## Checking the documentation

Install Doxygen and the packages from [docs/requirements.txt](../docs/requirements.txt) in a Python virtual environment. Run the same checks as the Pages workflow from the repository root:

```sh
(cd docs && doxygen Doxyfile)
sphinx-build -b html -W --keep-going docs docs/_build/html
```

Open `docs/_build/html/index.html` to review the result.

## Style

### C++ formatting

We use our own style guide for PlusLib. Here are the most important rules:
 - Use `lowerCamelCase` for variables and functions
 - Use `UpperCamelCase` for classes and structs
 - Use `UPPER_SNAKE_CASE` for macros
 - Braces should always be on the same line as the statement
 - Pointers and references are always to the left
 - Max column width is 120 characters
 - Operators should be surrounded by spaces
 - Commas should be followed by a space
 - Indents are 4 spaces

For further information, check out [.clang-format](../.clang-format).

We use the [clang-format](https://marketplace.visualstudio.com/items?itemName=xaver.clang-format) extension to format our code. You can use the `.clang-format` file in the root directory of the project to configure your IDE to use the same formatting rules as we do. You can also use the `clang-format` command line tool to format your code. You can find more information about the tool [here](https://clang.llvm.org/docs/ClangFormat.html).


### Commit messages

Commit titles should be short and descriptive. They should be written in the imperative mood, i.e. as if you were commanding someone. They should not end with a period. If you are fixing an issue, you should include the issue number in the commit title. Additional information can be provided in the commit body. For example:

```
Add support for Differential Drivetrains (fixes #42)

This commit adds support for Differential Drivetrains. It also adds a new class called DifferentialDrivetrain, which is a subclass of Drivetrain.
```

## Attribution

This guide was adapted from [contributing-gen](https://github.com/bttger/contributing-gen).
