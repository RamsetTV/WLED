# Source code of the WLED images of the LED-Controller boards

This branch is the source code of the ready-made WLED images in the repository [RamsetTV/esp32-boards](https://github.com/RamsetTV/esp32-boards). It consists of:

- WLED 16.0.1, commit `29b389df1c1aaec6ff53aea742d17063b985906c` (tag `v16.0.1` of WLED).
- My changes, one commit each. They are the same as the patches `ina226_shunt_microohm.patch`, `temperature_sensor_clone.patch`, `led_controller_board_usermod.patch`, `w5500_ethernet.patch` and `tx_power_default.patch` in the `firmware` folders of esp32-boards.
- The build settings of every published image in this folder: one subfolder per board revision with its file `platformio_override.ini`. A usermod or a driver is compiled only for the boards whose build settings list it.

Which state of a patch an image contains is written in the file `THIRD_PARTY_NOTICES.md` and in the folder `patches` next to the image in esp32-boards. Each tag of this branch is the exact source of the images that refer to it:

| Tag | Images | State of the changes |
|---|---|---|
| `esp32-boards-wled-16.0.1` | images published up to 2026-12-08 | first state of the three patches |
| `esp32-boards-wled-16.0.1-r2` | Nano V2.6, Mini V2.8, Lite V2.8, Lite Dev V2.6 | diagnostic texts of the usermod Temperature in English |
| `esp32-boards-wled-16.0.1-r3` | Max Dev V2.6, Max Eco Dev V2.6, Max Eco V2.6 | as r2, usermod `LED_Controller_board` extended (LEDs of the RJ45 jack, second INA226) |
| `esp32-boards-wled-16.0.1-r4` | Max V2.7 | as r3, Ethernet with the W5500 |
| `esp32-boards-wled-16.0.1-r5` | Nano V2.6.1 | as r2, build settings of the revision V2.6.1 |
| `esp32-boards-wled-16.0.1-r6` | Lite V2.8.1, Mini V2.8.1 | as r5, build flag `WLED_TX_POWER` (`tx_power_default.patch`) |
| `esp32-boards-wled-16.0.1-r7` | Max V2.7.1 | as r4, build flag `WLED_TX_POWER` (`tx_power_default.patch`) |

The source code of the libraries in the versions used for the images is attached to the release of the tag `esp32-boards-wled-16.0.1` as the file `esp32-boards_WLED-16.0.1_library-sources.zip`.

## Building

1. This branch is checked out.
2. The file `platformio_override.ini` of the board revision is copied from this folder into the main folder of WLED.
3. The firmware is built with PlatformIO: `pio run -e <environment>`. The name of the environment is in the file `platformio_override.ini`.

## Licence

WLED and my changes are licensed under the EUPL 1.2 (file `LICENSE` in the main folder). The ready-made images also contain libraries under other licences, among them the GPLv3. They are therefore distributed under the GPLv3. The file `THIRD_PARTY_NOTICES.md` next to each image in esp32-boards lists all components and their licences.
