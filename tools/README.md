# USB qualification for RMK keyboards

Run this from a local Linux console with a second keyboard for prompts and host suspend. Use a flash-linked firmware image, a visible animated lighting mode, and the factory key bindings for the tested keys and shortcuts. The full run needs access to the device's USB and Vial hidraw nodes and permission to change its runtime power policy under sysfs. Close Vial and any other tools holding the USB device open. Use a test keyboard with a saved Vial layout.

```sh
sudo python3 tools/qualify_usb.py kira /sys/bus/usb/devices/3-1
sudo python3 tools/qualify_usb.py gemini /sys/bus/usb/devices/3-1
```

Use `--second-port` if moving the cable to Gemini's second connector also changes the host USB port. Use `--smoke` for an automated run before the full hardware session.

| Check | What must pass |
| --- | --- |
| USB enumeration | Board USB identity, full-speed connection, remote-wake capability, HID classes, report sizes, interrupt endpoint directions and sizes |
| USB control and recovery | Endpoint halt and clear in both HID-IO directions, keyboard Boot/Report protocol changes, USB bus reset, Vial and HID-IO traffic after recovery |
| Keyboard and auxiliary input | Boot press/release, seven-key NKRO and all-up, consumer volume, system sleep, and mouse press/release reports. Kira also checks for phantom presses on individual switches |
| Lock outputs and lighting | Lock bits over control and interrupt OUT in both protocols, correct physical indicators, both PWM buses, individual RGB zones, VialRGB modes, adjustable press and release debounce |
| Configuration | Vial protocol, board ID, definition, layer count, temporary remap and restoration, remap persistence across two cold boots |
| USB power | Runtime autosuspend and Linux system sleep. LEDs must turn off. Host-initiated and keyboard-initiated resume must restore typing, animations, Vial, and HID-IO |
| DFU | HID-IO FlashMode acknowledgment, board-specific DFU enumeration and interface, then recovery to runtime after power-cycle |
| Dual USB connectors | Gemini repeats input, runtime suspend/wake, and DFU checks on the alternate physical connector |

To qualify **DFU download and reboot**, pass the intended release artifact using `--dfu-image`. For Kira, also pass `--kira-flasher /path/to/kiibohd-bootloader/tools/flash-kira.py`, and select the raw or signed application for the installed loader. For Gemini, supply its factory DFU image and install `dfu-util`. The runner asks before writing the image. Run the suite on the intended firmware build so its runtime results apply to that release. A board's release checklist should record the firmware commit, host/kernel, USB topology, bootloader, and the results for both connectors where applicable. A smoke pass does not qualify a release.

The runner restores runtime power policy and temporary remaps. If interrupted during the cold-boot Vial test, use the printed restoration record with the board's Vial client to restore the recorded original A binding before rerunning.
