# Source code of the WLED images of the LED-Controller boards

This branch is the source code of the ready-made WLED images in the repository [RamsetTV/esp32-boards](https://github.com/RamsetTV/esp32-boards). It consists of:

- WLED 16.0.1, commit `29b389df1c1aaec6ff53aea742d17063b985906c` (tag `v16.0.1` of WLED).
- My changes, one commit each. They are the same as the patches `ina226_shunt_microohm.patch`, `temperature_sensor_clone.patch` and `led_controller_board_usermod.patch` in the `firmware` folders of esp32-boards. The usermod `LED_Controller_board` is compiled only for the Lite, because only its build settings list it.
- The build settings of every published image in this folder: one subfolder per board revision with its file `platformio_override.ini`.

The source code of the libraries in the versions used for the images is attached to the release of the tag `esp32-boards-wled-16.0.1` as the file `esp32-boards_WLED-16.0.1_library-sources.zip`.

## Building

1. This branch is checked out.
2. The file `platformio_override.ini` of the board revision is copied from this folder into the main folder of WLED.
3. The firmware is built with PlatformIO: `pio run -e <environment>`. The name of the environment is in the file `platformio_override.ini`.

## Licence

WLED and my changes are licensed under the EUPL 1.2 (file `LICENSE` in the main folder). The ready-made images also contain libraries under other licences, among them the GPLv3. They are therefore distributed under the GPLv3. The file `THIRD_PARTY_NOTICES.md` next to each image in esp32-boards lists all components and their licences.
