# Windows / WSL2 development setup

This guide documents the working Windows development environment for the custom `esp32s3drone` board. The tested Linux distribution is Ubuntu 24.04 under WSL2, named `ardupilot`.

## Windows prerequisites

Install Visual Studio Code and its WSL extension. In PowerShell, install USB/IP support:

```powershell
winget install --interactive --exact dorssel.usbipd-win
wsl --list --verbose
wsl -d ardupilot
```

For a new Ubuntu 24.04 distribution, consult `wsl --help` for the installation and naming options supported by your WSL version. Keep the repository in the Linux filesystem rather than under `/mnt/c`.

## USB interfaces

| Function | VID:PID | Example BUSID | Example Windows port | WSL interface |
|---|---|---|---|---|
| CP210x UART / flash | `10c4:ea60` | `2-1` | COM5 | `/dev/ttyUSB0` |
| Native USB Serial/JTAG | `303a:1001` | `2-4` | COM6 | libusb |

COM numbers are not used by the Linux build or debug tools. BUSIDs and Linux device numbers can change.

## PowerShell cheat sheet

```powershell
# Inspect devices
usbipd list
# Share devices (administrator; use current BUSIDs)
usbipd bind --busid 2-1
usbipd bind --busid 2-4
# Attach to WSL
usbipd attach --wsl --busid 2-1
usbipd attach --wsl --busid 2-4
# Detach
usbipd detach --busid 2-1
usbipd detach --busid 2-4
# Remove sharing (administrator)
usbipd unbind --busid 2-1
usbipd unbind --busid 2-4
```

`Not shared` means binding is required; `Shared` means attachment is required; `Attached` means the device is available to WSL. Sharing normally persists, but attachment may need repeating after unplugging or restarting.

### Optional hardware-ID attachment

Check `usbipd attach --help` first. The following options have not been tested in this setup and depend on the installed version. Use BUSIDs if multiple devices have the same VID:PID.

```powershell
usbipd attach --wsl --hardware-id 10c4:ea60
usbipd attach --wsl --hardware-id 303a:1001
```

Optional automatic reattachment (one foreground terminal per device):

```powershell
usbipd attach --wsl --hardware-id 10c4:ea60 --auto-attach
usbipd attach --wsl --hardware-id 303a:1001 --auto-attach
```

## Linux USB permissions

Run in WSL:

```bash
sudo apt install -y usbutils
lsusb
ls -l /dev/ttyUSB* /dev/ttyACM*
groups
```

If `dialout` is missing, run `sudo usermod -aG dialout "$USER"` and start a fresh login session.

The following JTAG rule resolved `LIBUSB_ERROR_ACCESS` in the tested environment:

```bash
sudo tee /etc/udev/rules.d/99-esp32-jtag.rules >/dev/null <<'RULE'
SUBSYSTEM=="usb", ATTR{idVendor}=="303a", ATTR{idProduct}=="1001", MODE="0660", GROUP="dialout"
RULE
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
sudo udevadm settle
lsusb -d 303a:1001
ls -l /dev/bus/usb/*/*
```

The matching USB node should be owned by `root:dialout` with mode `0660`. A running udev service is required. If permissions do not update, detach and reattach the device.

### Optional persistent UART name

This is a proposed improvement, not part of the tested configuration. It assumes only one matching CP210x; add a serial-number match if necessary.

```bash
sudo tee /etc/udev/rules.d/99-ardupilot-uart.rules >/dev/null <<'RULE'
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="ardupilot_uart", GROUP="dialout", MODE="0660"
RULE
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
sudo udevadm settle
ls -l /dev/ardupilot_uart
```

After verifying the link, replace `/dev/ttyUSB0` in the flash and serial monitor tasks with `/dev/ardupilot_uart`.

## Daily startup

```powershell
wsl -d ardupilot --exec /bin/true
usbipd list
# Use the current BUSIDs; skip devices already attached.
usbipd attach --wsl --busid 2-1
usbipd attach --wsl --busid 2-4
wsl -d ardupilot --cd /home/ardupilot/Development/ardupilot code .
```

Other WSL commands:

```powershell
wsl --list --verbose
wsl --terminate ardupilot
wsl --shutdown
```

The last command stops all WSL distributions. See [Build setup](BUILD_SETUP.md) and [Hardware debugging](DEBUGGING.md).
