// Copyright (c) 2026 RamsetTV
// Licensed under the EUPL-1.2 (the licence of WLED). Part of the W5500 Ethernet support for WLED 16.0.1.
//
// Glue between WLED and the ESP-IDF W5500 driver, see w5500_glue.h.
// The register map and the SPI frame format are taken from w5500.h (ESP-IDF v4.4.8, Apache-2.0).
#ifndef CONFIG_ETH_SPI_ETHERNET_W5500
#define CONFIG_ETH_SPI_ETHERNET_W5500 1
#endif
#include <string.h>
#include "esp_eth.h"
#include "driver/spi_master.h"
#include "w5500.h"
#include "w5500_glue.h"

esp_eth_mac_t *w5500_glue_new_mac(spi_device_handle_t spi, int int_gpio_num, const eth_mac_config_t *mac_config)
{
    eth_w5500_config_t cfg = ETH_W5500_DEFAULT_CONFIG(spi);
    cfg.int_gpio_num = int_gpio_num;
    return esp_eth_mac_new_w5500(&cfg, mac_config);
}

esp_eth_phy_t *w5500_glue_new_phy(const eth_phy_config_t *phy_config)
{
    return esp_eth_phy_new_w5500(phy_config);
}

esp_err_t w5500_glue_read_version(spi_device_handle_t spi, uint8_t *version)
{
    spi_transaction_t trans;
    memset(&trans, 0, sizeof(trans));
    // same frame as w5500_read() of the driver for a one byte register: 16 bit address phase (sent as "command"),
    // 8 bit control phase (sent as "address"), variable data length mode
    trans.flags = SPI_TRANS_USE_RXDATA;
    trans.cmd = (W5500_REG_VERSIONR >> W5500_ADDR_OFFSET);
    trans.addr = ((W5500_REG_VERSIONR & 0xFFFF) | (W5500_ACCESS_MODE_READ << W5500_RWB_OFFSET) | W5500_SPI_OP_MODE_VDM);
    trans.length = 8;
    esp_err_t err = spi_device_polling_transmit(spi, &trans);
    if (err == ESP_OK && version) *version = trans.rx_data[0];
    return err;
}
