# ESP32 YouTube TV Controller

A small ESP32-S3 device that connects to your home Wi-Fi, pairs with the YouTube app on a TV, monitors playback events, and can automatically skip skippable ads.

> **Note:** This project uses YouTube's unofficial Lounge protocol. YouTube may change it at any time, so pairing or playback features may stop working without changes to the firmware.

## Contents

- [What it does](#what-it-does)
- [Hardware](#hardware)
- [Build and upload](#build-and-upload)
- [First-time setup](#first-time-setup)
- [Using the controller](#using-the-controller)
- [For developers](#for-developers)
- [Troubleshooting](#troubleshooting)
- [Security and limitations](#security-and-limitations)

## What it does

- Creates a temporary setup Wi-Fi access point.
- Lets you connect the device to your home Wi-Fi from a phone.
- Pairs with a TV using the YouTube pairing code.
- Connects to the YouTube Lounge service and listens for playback and ad events.
- Can automatically send `skipAd` when an ad is skippable.
- Provides a web dashboard for status and available controls.

The dashboard and firmware status are based on the information exposed by the YouTube Lounge connection. Not every TV or YouTube app version is guaranteed to expose the same information.

## Hardware

### Main hardware

- ESP32-S3 development board.
- USB cable and a suitable USB power supply.
- Optional enclosure.

The current project is designed around an ESP32-S3 board with sufficient flash and PSRAM. Check your exact board's memory configuration before building.

### Optional IR hardware

The firmware may include IR receiver/transmitter support. IR is not required for the Wi-Fi/YouTube Lounge ad-skip method. Do not add IR components unless you intend to use the IR features.

## Build and upload

1. Install [Visual Studio Code](https://code.visualstudio.com/).
2. Install the PlatformIO IDE extension.
3. Open the project folder containing `platformio.ini`.
4. Connect the ESP32-S3 by USB.
5. Check the board, flash size, PSRAM settings and upload port in `platformio.ini`.
6. Build the project.
7. Upload the firmware to the board.
8. Open the PlatformIO Serial Monitor if you need startup or diagnostic logs.

The project uses the Arduino framework and includes ArduinoJson and IRremoteESP8266 dependencies in its PlatformIO configuration. PlatformIO should install the declared libraries during the build.

**Before uploading:** make sure the selected PlatformIO environment and memory settings match your physical board. Incorrect flash or PSRAM settings can prevent the firmware from booting.

## First-time setup

1. Power on the ESP32.
2. On your phone, open Wi-Fi settings and connect to the controller's setup access point. Its name is shown by the device or in the startup logs.
3. If your phone says the network has no internet, choose to stay connected.
4. Open the setup page at:

   **http://192.168.7.1**

5. Select your home Wi-Fi network and enter its password. If the network is hidden, use the hidden-network option if shown by the firmware.
6. Save the Wi-Fi settings and allow the device to connect.
7. Open YouTube on the TV and find the TV pairing code in the YouTube app's TV/link-device settings.
8. Enter the pairing code in the controller's pairing page and submit it.
9. Wait for the dashboard to show that the TV is paired and the Lounge connection is active.

Keep the phone and TV on the same local network as the ESP32. Network isolation, guest Wi-Fi, or router client isolation may prevent communication.

## Using the controller

Open **http://192.168.7.1** while connected to the controller's setup access point, or use the device's reachable local address if the firmware and network configuration allow it.

The dashboard is intended to show information such as:

- Home Wi-Fi connection status.
- TV pairing and YouTube connection status.
- Current playback information when supplied by YouTube.
- Ad detection and whether skipping is enabled.
- Automatic-skip setting.
- Manual skip control, where available.

### Automatic skip

When automatic skip is enabled, the firmware waits briefly after detecting a skippable ad, checks that the ad is still active and skippable, and then sends the YouTube `skipAd` command. A cooldown helps prevent repeated commands.

Automatic skipping depends on YouTube sending usable ad events. It cannot skip ads that YouTube does not mark as skippable.

### Resetting setup

Use the reset or clear-configuration option provided by the firmware. The current firmware also supports clearing configuration with the physical BOOT button: hold it for approximately five seconds as handled by the firmware, then allow the device to restart. After clearing settings, repeat first-time setup.

## For developers

### Project structure

- `platformio.ini` — board, framework, build, upload and library settings.
- `partitions.csv` — flash partition layout, if included in the project.
- `src/main.cpp` — firmware, setup portal, Wi-Fi handling, pairing, Lounge connection, event processing and dashboard routes.

Names and exact locations may change as the project develops.

### Main firmware flow

1. Load saved configuration from ESP32 NVS.
2. Start the setup access point and web server.
3. Connect to the configured home Wi-Fi.
4. Pair with YouTube and obtain the Lounge credentials.
5. Open a Lounge session and subscribe to playback events.
6. Update playback/ad state from received events.
7. If automatic skip is enabled and the ad is skippable, queue and send `skipAd`.

The Lounge work runs separately from the web-server loop so network polling does not unnecessarily block dashboard requests.

### Development guidelines

- Make small, focused changes and preserve working pairing and event handling.
- Avoid blocking delays in the main web-server loop.
- Keep network operations bounded by timeouts.
- Protect shared state accessed by multiple FreeRTOS tasks.
- Do not retry a command blindly when the connection fails after the command may have reached YouTube.
- Check event fields before updating state; missing fields should not accidentally leave stale ad or skip status.
- Keep credentials and tokens out of logs and source control.
- Test Wi-Fi setup, pairing, playback events, ad detection, manual skip and automatic skip after changes.

### Adding a feature

1. Identify the relevant firmware section or web route.
2. Check how the feature interacts with the web loop and Lounge task.
3. Add the smallest implementation that meets the requirement.
4. Add status output or diagnostics where useful, without logging secrets.
5. Build with PlatformIO.
6. Test on the actual ESP32 and TV. A successful compile alone does not prove the YouTube protocol works.

## Troubleshooting

| Problem | Things to check |
|---|---|
| Setup page will not open | Connect to the controller's AP and visit `http://192.168.7.1`; stay connected even if the phone reports no internet. |
| Wi-Fi scan fails | Retry the scan, check signal strength, and confirm the board and router support the network's band and security settings. |
| Home Wi-Fi will not connect | Recheck the SSID/password and try a 2.4 GHz network if required by the board/router setup. |
| Pairing fails | Generate a fresh code on the TV, enter it promptly, and confirm the TV and ESP32 have internet access. |
| Lounge connection fails | Re-pair, check the network, and remember that YouTube may change its unofficial protocol. |
| Ad is detected but not skipped | Confirm automatic skip is enabled and the event says skipping is enabled; not all ads are skippable. |
| Dashboard does not show playback details | The YouTube app may not provide those fields, or the Lounge session may not be connected. |

For diagnosis, collect the serial log, dashboard status and the exact action that caused the problem. Remove Wi-Fi passwords, tokens and other private information before sharing logs.

## Security and limitations

- The setup page can change Wi-Fi and pairing settings. Do not leave the device's setup network accessible to untrusted people.
- The current prototype uses `setInsecure()` for HTTPS. Traffic is encrypted, but the firmware does not verify the server certificate. This should be replaced with certificate validation for a production device.
- Do not publish Wi-Fi passwords, pairing credentials, Lounge tokens or private logs.
- YouTube Lounge is not a documented public API for this project. Compatibility is not guaranteed.
- This project is an independent community project and is not affiliated with or endorsed by YouTube or Google.

## Contributing

Bug reports and feature contributions are welcome. Include your board model, firmware version, PlatformIO build result, relevant redacted logs, and steps to reproduce the issue. Keep pull requests focused and update this README when setup or operation changes.

## Thanks
 - https://github.com/FabioGNR/pyytlounge

 