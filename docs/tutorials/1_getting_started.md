# 1 - Getting Started

## Installation - VS Code

We recommend using [Visual Studio Code](https://code.visualstudio.com/) as a code editor. Click on the link and click the download button, as shown in the image below:
![vscode](../assets/1_getting_started/download-visual-studio-code.png)

## Installation - PROS

[PROS](https://pros.cs.purdue.edu/) provides the tooling needed to build and upload programs. It can be installed as a VSCode [Extension](https://marketplace.visualstudio.com/items?itemName=sigbots.pros). Simply click on the blocks at the bottom of the sidebar on the left in VSCode, search up `PROS`, and click `install`, as shown in the image below:

![pros](../assets/1_getting_started/install-pros.png)

After the extension has been downloaded, you should see a notification as seen in the image below. Click install, and wait for it to finish:

![pros-toolchain](../assets/1_getting_started/download-pros-toolchain.png)

After the toolchain has been installed, you can create a new PROS project. Select the PROS logo in the sidebar, click `Create Project`, select an empty folder for the project, give it a suitable name, e.g `1010N-Spin-Up`, select `v5`, and for kernel version select `4.2.1` or `4.2.2`. A notification in the bottom right will pop up notifying you that the project is being created. VSCode will open a new window as soon as it is ready. There will be a popup asking whether to "trust" the folder, click `yes`. You have now installed PROS and created your first project!

## Installation - clangd

[clangd](https://marketplace.visualstudio.com/items?itemName=llvm-vs-code-extensions.vscode-clangd) is a linter and provides code completion, and is essential for any programmer. We recommend this over the [C/C++](https://marketplace.visualstudio.com/items?itemName=ms-vscode.cpptools) extension as its much faster.

To install clangd, repeat the steps to install the PROS extension, but search up `clangd` instead of `PROS`. After it has been installed, open the `main.cpp` file in your project. A notification from clangd will appear in the bottom right stating that it needs to install. Click `install` and wait for it to finish installing. If the notification does not appear, ensure you have clangd installed and reopen `main.cpp`. You have now installed clangd!

## PlusLib installation

With your robot project open, follow the [PlusLib installation guide](../download.md). In new code, include `"pluslib/api.hpp"` and use `pluslib::`. Next, [download the annotated main.cpp](../example-main.md) to see the pieces together, or [configure your drivetrain and sensors](2_configuration.md) step by step.

### Using existing LemLib examples

After installing PlusLib, examples written for LemLib 0.5.6 can keep their existing `#include "lemlib/api.hpp"` and `lemlib::` names. You do not need to install a second library. The repository also includes a [legacy-style example program](https://github.com/Offbrand-Window/PlusLib/blob/main/src/main.cpp) that demonstrates these compatible names.
