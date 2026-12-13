// Copyright (c) 2026 RamsetTV
// Licensed under the EUPL-1.2 (the licence of WLED). Part of the W5500 Ethernet support for WLED 16.0.1.

/*
 * Glue between WLED and the ESP-IDF W5500 driver (esp_eth_mac_w5500.c, esp_eth_phy_w5500.c).
 *
 * The precompiled Arduino core 2.0.18 is built without CONFIG_ETH_SPI_ETHERNET_W5500, so the declarations of the
 * W5500 driver are hidden in esp_eth_mac.h and esp_eth_phy.h. These C wrappers are compiled with the option set and
 * give the C++ code of WLED access to the driver.
 */
#ifndef W5500_GLUE_H
#define W5500_GLUE_H

#include "esp_eth.h"
#include "driver/spi_master.h"

#ifdef __cplusplus
extern "C" {
#endif

// Creates the MAC object (also starts the receive task of the driver). Returns NULL on error.
esp_eth_mac_t *w5500_glue_new_mac(spi_device_handle_t spi, int int_gpio_num, const eth_mac_config_t *mac_config);

// Creates the PHY object. Returns NULL on error.
esp_eth_phy_t *w5500_glue_new_phy(const eth_phy_config_t *phy_config);

// Reads the chip version register of the W5500 (value 0x04 for a W5500) over the given SPI device.
// Returns ESP_OK if the transfer worked; the value read is stored in *version.
esp_err_t w5500_glue_read_version(spi_device_handle_t spi, uint8_t *version);

#define W5500_CHIP_VERSION 0x04

#ifdef __cplusplus
}
#endif

#endif
