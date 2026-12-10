# ESP32-S3 build and flash setup

## Tested baseline

- Ubuntu 24.04 under WSL2, distribution `ardupilot`.
- Private ArduPilot fork, branch `ESP32S3_CAMERA_PORT`.
- Board `esp32s3drone`, vehicle ArduPlane.
- ESP-IDF commit `cc3203dc4f087ab41b434afff1ed7520c6d90993` (v5.3.1-1-gcc3203dc4f0).
- Xtensa GCC 13.2.0, Python 3.12, esptool 4.14.0.

These versions describe the tested branch, not every upstream ArduPilot revision.

## Clone and prerequisites

Configure a GitHub SSH key with access to the private fork before cloning. Do not commit private keys.

```bash
mkdir -p ~/Development
cd ~/Development
git clone --recurse-submodules --branch ESP32S3_CAMERA_PORT git@github.com:FabianB93/ardupilot.git
cd ardupilot
git status
git submodule update --init --recursive
sudo apt update
sudo apt install -y git wget flex bison gperf cmake ninja-build ccache libffi-dev libssl-dev dfu-util python3-pip python3-venv python3-setuptools
python3 -m venv --system-site-packages ~/venv-ardupilot
source ~/venv-ardupilot/bin/activate
SKIP_AP_GRAPHIC_ENV=1 Tools/environment_install/install-prereqs-ubuntu.sh -y
source ~/.profile
```

The graphics skip option avoids the slow wxPython source build encountered during setup. It is not required for embedded firmware. Check the branch's prerequisite script if reproducing on another revision.

## ESP-IDF installation

From the repository root, with the ArduPilot virtual environment active:

```bash
./Tools/scripts/esp32_get_idf.sh
```

The tested script has a checkout-directory issue and a quoted `$COMMIT` comparison. An initial checkout error occurred, although the later checkout reached the correct ESP-IDF commit. Verify explicitly:

```bash
cd ~/Development/ardupilot/modules/esp_idf
git rev-parse HEAD
git submodule status --recursive
```

If a fresh clone has conflicting nested submodule files, first ensure there are no local changes to preserve. The following recovery discards submodule working-tree changes:

```bash
git submodule deinit -f --all
git submodule sync --recursive
git submodule update --init --recursive
```

Verify the expected commit and that recursive submodules are initialized at their recorded revisions. The recovery sequence itself was not independently confirmed in the setup logs.

Install and activate the ESP-IDF tools:

```bash
# Leave the ArduPilot venv if active.
deactivate
cd ~/Development/ardupilot/modules/esp_idf
./install.sh esp32s3
unset IDF_PATH
source ./export.sh
idf.py --version
xtensa-esp32s3-elf-gcc --version
python -m pip install empy==3.3.4 pexpect
python -c 'import em, pexpect; print(em.__version__, pexpect.__version__)'
```

Install Python dependencies in the active ESP-IDF environment, not the Ubuntu system Python. This resolves the PEP 668 error and the missing EmPy error seen during the build.

## Build ArduPlane

```bash
cd ~/Development/ardupilot
unset IDF_PATH
source modules/esp_idf/export.sh
./waf configure --board=esp32s3drone
./waf plane -j$(nproc)
```

For a debug build, configure with `--debug` before building. Reflash after changing build configuration. Use the vehicle-specific Waf target rather than `./waf build`.

Artifacts:

- `build/esp32s3drone/esp-idf_build/ardupilot.bin`
- `build/esp32s3drone/esp-idf_build/ardupilot.elf`
- `build/esp32s3drone/esp-idf_build/flash_args`
- `build/esp32s3drone/compile_commands.json`

The tested release image was `0x1db150` bytes, with approximately 38% free in the `0x300000`-byte application partition. Debug builds may be larger; check the build output.

## Flash and monitor

Attach the CP210x adapter using [WSL2 setup](WSL2_SETUP.md). Remove the propeller before bench testing.

```bash
cd ~/Development/ardupilot
unset IDF_PATH
source modules/esp_idf/export.sh
python -m esptool --chip esp32s3 --port /dev/ttyUSB0 chip_id
cd build/esp32s3drone/esp-idf_build
python -m esptool --chip esp32s3 --port /dev/ttyUSB0 --baud 115200 write_flash @flash_args
python -m serial.tools.miniterm /dev/ttyUSB0 115200 --raw
```

Exit miniterm with Ctrl+]. Close it before flashing. The tested flash layout uses bootloader `0x0`, partition table `0x10000`, application `0x20000`, and a configured 16 MB flash. Use the generated `flash_args`, not hard-coded offsets.

If esptool reports wrong boot mode (`0x14`), the chip did not enter download mode. Flashing at 115200 worked in the subsequent test, but the original failure's cause was not established. If necessary, manually hold BOOT, pulse RESET, release BOOT and retry with `--before no_reset` before `write_flash`.

## VS Code

Open the repository from WSL using `code .`. Install Microsoft C/C++ (`ms-vscode.cpptools`) in WSL, not just Windows. Trust the workspace if appropriate. The existing `.vscode/tasks.json` uses `/bin/bash`, exports ESP-IDF for each task, and runs the commands above. Keep the working 115200 baud flash setting.

Recommended workspace settings include `C_Cpp.default.compileCommands` pointing to `${workspaceFolder}/build/esp32s3drone/compile_commands.json` and the ESP-IDF Python interpreter under `${env:HOME}/.espressif/python_env/idf5.3_py3.12_env/bin/python3`.

See [Hardware debugging](DEBUGGING.md) for the debug configuration.
