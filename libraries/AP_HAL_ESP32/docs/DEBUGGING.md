# ESP32-S3 hardware debugging with VS Code

The tested setup uses the ESP32-S3 native USB Serial/JTAG controller (`303a:1001`) for OpenOCD and a separate CP210x UART (`10c4:ea60`) for flashing and serial output. OpenOCD uses libusb, not a COM port or `/dev/ttyACM0`.

## Prerequisites

- Complete [WSL2 setup](WSL2_SETUP.md) and [Build setup](BUILD_SETUP.md).
- Install Microsoft C/C++ (`ms-vscode.cpptools`) in the WSL extension host.
- Attach both USB devices to WSL.
- Remove the propeller and disconnect motor power where practical. Halting the CPU can interrupt flight-control timing and leave outputs in an unsafe state.
- Ensure the flashed binary and local ELF are from the same build.

## Start OpenOCD

From the repository root:

```bash
unset IDF_PATH
source modules/esp_idf/export.sh
openocd -f board/esp32s3-builtin.cfg -c 'adapter speed 1000' -c 'init' -c 'reset halt' -c 'esp appimage_offset 0x20000'
```

The tested OpenOCD version is `v0.12.0-esp32-20240318`. Expected output includes:

```text
Info : esp_usb_jtag: Device found.
Info : JTAG tap: esp32s3.cpu0 tap/device found
Info : JTAG tap: esp32s3.cpu1 tap/device found
Info : [esp32s3.cpu0] Examination succeed
Info : [esp32s3.cpu1] Examination succeed
Info : Listening on port 3333 for gdb connections
```

The application offset matches the tested partition layout. Recheck it if the partition table changes. Keep OpenOCD running in a separate terminal.

## VS Code tasks.json

The following is the tested OpenOCD task object; retain the other existing build and flash tasks.

```json
{
    "label": "ArduPilot: Start OpenOCD",
    "type": "process",
    "command": "/bin/bash",
    "args": [
        "-c",
        "unset IDF_PATH; source modules/esp_idf/export.sh && exec openocd -f board/esp32s3-builtin.cfg -c 'adapter speed 1000' -c 'init' -c 'reset halt' -c 'esp appimage_offset 0x20000'"
    ],
    "options": { "cwd": "${workspaceFolder}" },
    "isBackground": true,
    "presentation": {
        "reveal": "always", "panel": "dedicated", "focus": false,
        "clear": true, "showReuseMessage": false
    },
    "problemMatcher": []
}
```

Start this task manually. It does not have a background readiness matcher for automatic `preLaunchTask` use.

## VS Code launch.json

Verify the GDB path with `find ~/.espressif/tools/xtensa-esp-elf-gdb/ -name '*-gdb'`. The following configuration was used for the successful debugging setup:

```json
{
    "version": "0.2.0",
    "configurations": [
        {
            "name": "ArduPlane ESP32-S3 Drone: Debug",
            "type": "cppdbg",
            "request": "launch",
            "program": "${workspaceFolder}/build/esp32s3drone/esp-idf_build/ardupilot.elf",
            "cwd": "${workspaceFolder}",
            "MIMode": "gdb",
            "miDebuggerPath": "${env:HOME}/.espressif/tools/xtensa-esp-elf-gdb/14.2_20240403/xtensa-esp-elf-gdb/bin/xtensa-esp32s3-elf-gdb",
            "miDebuggerServerAddress": "localhost:3333",
            "stopAtEntry": false,
            "externalConsole": false,
            "setupCommands": [
                { "text": "set pagination off", "ignoreFailures": true },
                { "text": "set remotetimeout 20", "ignoreFailures": false }
            ],
            "postRemoteConnectCommands": [
                { "text": "monitor reset halt", "ignoreFailures": false },
                { "text": "maintenance flush register-cache", "ignoreFailures": true }
            ],
            "launchCompleteCommand": "exec-continue",
            "logging": { "engineLogging": false, "trace": false, "traceResponse": false }
        }
    ]
}
```

## Debug workflow

1. Configure with `--debug` if needed, build ArduPlane and flash the matching image. Release firmware can also be debugged, but optimization may obscure variables and stepping.
2. Start OpenOCD and wait for port 3333.
3. Set a breakpoint in a reachable ArduPlane or HAL function.
4. Select `ArduPlane ESP32-S3 Drone: Debug` and press F5.
5. Inspect variables, registers, threads and call stack. Use F10 to step over, F11 to step into, Shift+F11 to step out, F5 to continue and Shift+F5 to stop debugging.
6. Stop the OpenOCD task when finished. Reset the board for normal operation if necessary.

## Troubleshooting

| Symptom | Action |
|---|---|
| `LIBUSB_ERROR_ACCESS` | Apply the JTAG udev rule in the WSL2 guide and verify group permissions. |
| JTAG device not found | Check `usbipd list` in Windows and `lsusb -d 303a:1001` in WSL. |
| Debug type `cppdbg` not supported | Install Microsoft C/C++ in WSL and reload VS Code. |
| Connection refused on port 3333 | Start OpenOCD; inspect its output and check for another running instance. |
| Breakpoint not hit / variables optimized out | Check ELF/image match, reachable code, optimization and hardware breakpoint availability. |
| GDB executable missing | Verify the installed GDB path and version. |
| Flashing fails during debug | Stop GDB/OpenOCD and close the UART monitor before retrying. |

## Validation status

USB permissions, both JTAG CPU TAPs, OpenOCD GDB server and VS Code debugging were successfully tested. A separate debug-build size check and comprehensive runtime validation of sensors, camera and flight-control behavior remain outside this setup validation.
