W5500 SPI Ethernet driver for the ESP32 (used by wled00/w5500_eth.cpp, build flag WLED_USE_W5500)

esp_eth_mac_w5500.c, esp_eth_phy_w5500.c, w5500.h
  Source: ESP-IDF v4.4.8, https://github.com/espressif/esp-idf/tree/v4.4.8/components/esp_eth/src
  Copyright Espressif Systems (Shanghai) PTE LTD, Apache License 2.0 (LICENSE-ESP-IDF.txt, header of each file).
  Changed: one block added after the license header of the two .c files (define of CONFIG_ETH_SPI_ETHERNET_W5500, reason
  given in the comment there). Nothing else is changed.
  Why these files are here: the precompiled library libesp_eth.a of the Arduino core 2.0.18 (ESP-IDF 4.4.8) does not contain
  the W5500 driver.

w5500_glue.c, w5500_glue.h
  Part of WLED. Wrappers that make the driver functions usable from C++ and a read of the chip version register.
