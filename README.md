# Tanmatsu USB/IP server

A [Tanmatsu](https://docs.tanmatsu.cloud) app that shares the USB device plugged into the Tanmatsu's USB-A port
with a Linux computer over WiFi. It speaks USB/IP, the protocol of the Linux `usbip` tools and the `vhci-hcd`
driver, so the device shows up on the computer as if it were plugged in there, and the computer's own drivers
use it.

* USB/IP v1.1.1 server on TCP port 3240; the device is offered as bus ID `1-1`
* Low, full and high speed devices on the ESP32-P4's USB high-speed host port
* Control, bulk and interrupt transfers; isochronous IN (webcams, microphones) through a read-ahead buffer
* The screen shows the Tanmatsu's IP address and the port

## Using it

1. Connect the Tanmatsu to your WiFi network in the launcher, then start the app. The screen shows its IP address.
2. Plug a USB device into the USB-A port.
3. On the Linux computer, with the usbip tools installed (the `usbip` package on Debian and Arch Linux,
   `linux-tools-generic` on Ubuntu):

```sh
sudo modprobe vhci-hcd                    # the virtual USB host controller
usbip list -r <ip>                        # shows the device on the Tanmatsu
sudo usbip attach -r <ip> -b 1-1          # the device now appears in lsusb
sudo usbip port                           # attached devices and their port numbers
sudo usbip detach -p <port>               # give the device back
```

`tools/test_usbip.sh <ip>` runs the list and attach steps and shows the new device. F1 goes back to the launcher.

**Limits.** One device, and one computer at a time: a second `usbip attach` is refused as busy until the first one
detaches. Isochronous OUT (USB speakers, for example) is not supported. Everything goes over WiFi, so speed and
latency are those of the WiFi link: USB storage reaches about 1–2 MB/s, a webcam streaming 1080p MJPEG about 5–9
frames per second. Unplugging the device ends the session; plug it in again and attach again.

**Security.** USB/IP has no authentication and no encryption. Anyone on the same network can attach the device
while the app runs, and all USB traffic crosses the network in the clear. Use it on a network you trust.

## Building

The app uses ESP-IDF v6.0.2. The Makefile takes it from `~/.espressif/v6.0.2` (as the Espressif installer puts
it) or from `esp-idf/` in the project directory, which `make prepare` creates.

```sh
make build        # build for the Tanmatsu
make flash        # build and flash over USB (/dev/ttyACM0, or PORT=...)
make monitor      # serial monitor
```

`make format` formats the sources with clang-format. Settings changed with `make menuconfig` only end up in the
local `sdkconfig_tanmatsu`, which is ignored by git; copy lasting changes to `sdkconfigs/tanmatsu`.

## Releasing

Every push builds the launcher package: `metadata/` (`metadata.json` and the icons), `application.bin`, the
README, `LICENSE` and the licenses of the components in `LICENSES/`. Pushing a tag `vX.Y.Z` and making a release
for it sets the version in the packaged `metadata.json` to X.Y.Z, adds `tanmatsu.zip` to the release and opens
(or updates) a pull request on [the app repository](https://github.com/Nicolai-Electronics/app-repository) that
puts the package in `nl.nicolaielectronics.usbip/`. This needs the repository secret `APP_REPOSITORY_TOKEN`: a
token that may push branches to the app repository and open pull requests there.

## Development

The server is `main/usbip_server.c`; `main/usbhs.c` runs the USB host stack on the high-speed port only (the
full-speed port carries the USB serial console). The tools in `tools/` test it from a PC:

* `tools/test_handshake.py <ip>` and `tools/test_pending_abort.py <ip>` speak the USB/IP protocol directly over
  TCP, so they need neither root nor `vhci-hcd`
* `tools/mon.py` shows the log of the USB serial console (`-r` resets the board first)
* `tools/speedtest.py <ip>` measures WiFi throughput against the test server the app runs on TCP port 5001

## License

Copyright 2027 Nicolai Electronics. This repository is licensed under the terms of the [MIT license](LICENSE).
The ESP-IDF components that the component manager downloads into `managed_components` keep their own licenses.
