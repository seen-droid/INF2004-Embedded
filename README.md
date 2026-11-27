> [!IMPORTANT]
> This repository is a public mirror of a private one with all previous commit history removed. This was because some commits contained sensitive information. If you would like to see the full commit history, please email one of our team members to request for access to the private repository.

## Building
This project was compiled using the [Raspberry Pi Pico](https://marketplace.visualstudio.com/items?itemName=raspberry-pi.raspberry-pi-pico) extension for Visual Studio Code (hereinafter shortened to VSCode). See the [Manual Compilation](#manual-compilation) section if you want to compile this _without_ the extension. To clone this project:
```
git clone https://github.com/seen-droid/INF2004-Embedded.git
```
### Requirements
- Raspberry Pi Pico W
- [pico-sdk v2.3.1](https://github.com/raspberrypi/pico-sdk) (if compiling **without** Raspberry Pi Pico extension)
- [FreeRTOS](https://github.com/FreeRTOS/FreeRTOS-Kernel/releases)
- [CMake](https://cmake.org/)
- [CMake Tools extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode.cmake-tools) (if compiling **with** Raspberry Pi Pico extension)
- [Make](https://www.gnu.org/software/make/) (if compiling **without** Raspberry Pi Pico extension)

### VSCode
You will first have to install CMake. You can use your distribution's package manager if you are using a **Linux** environment. If you are on **Windows**, you can either download the CMake binaries from the website or use a package manager like [Scoop](https://github.com/ScoopInstaller/Scoop). After that, install both the Raspberry Pi Pico and CMake Tools extensions.

Download a FreeRTOS kernel release and extract the contents somewhere (e.g. `C:\Users\username\FreeRTOS-Kernel` if on Windows or `/home/user/Projects/FreeRTOS-Kernel` if on Linux). In VSCode, open the command palette (default `Ctrl` + `Shift` + `P`), type 'CMake: Open CMake Tools Extension Settings' and press enter. Scroll down until you find a section titled 'CMake: Configure Environment'. Add an entry, with `FREERTOS_KERNEL_PATH` in Item coulmn and the path to the FreeRTOS-Kernel in the Value column (e.g. `C:\Users\username\FreeRTOS-Kernel`).

In the Raspberry Pi Pico extension menu, click on 'Import Project' under 'General'. Change Location to where you cloned the project (usually the current working directory) and select v2.3.1 as the SDK version. Make sure to also select 'Enable CMake-Tools extension integration'. Once you have done this, VSCode should restart. Finally, find 'Switch Board' under 'Project' and select 'pico_w'. You should now be able to compile the project from either the Raspberry Pi Pico or CMake Tools extension.

### Manual Compilation
Install CMake and Make. You can use your distribution's package manager if you are using a **Linux** environment. If you are on **Windows**, you can either download the CMake and Make binaries from the website or use a package manager like [Scoop](https://github.com/ScoopInstaller/Scoop).

Download a FreeRTOS kernel release and extract the contents somewhere (e.g. `C:\Users\username\FreeRTOS-Kernel` if on Windows or `/home/user/Projects/FreeRTOS-Kernel` if on Linux). Do the same for pico-sdk. Next, you will have to configure environmental variables for FreeRTOS and pico-sdk.

On Linux:
```bash
export FREERTOS_KERNEL_PATH=/path/to/kernel
export PICO_SDK_PATH=/path/to/sdk
```

On Windows:
```powershell
New-Item -Path Env:\FREERTOS_KERNEL_PATH -Value 'C:\path\to\kernel'
New-Item -Path Env:\PICO_SDK_PATH -Value 'C:\path\to\sdk'
```

**Note:** these commands are only valid for the lifetime of the current terminal session; you will have to re-run these commands every time you open a new terminal session.

Finally, to compile the project, run the following commands:
```bash
mkdir build
cd build
cmake -DPICO_BOARD=pico_w ..
make -j8 app
```
