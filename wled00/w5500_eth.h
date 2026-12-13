// Copyright (c) 2026 RamsetTV
// Licensed under the EUPL-1.2 (the licence of WLED). Part of the W5500 Ethernet support for WLED 16.0.1.

#ifndef WLED_W5500_ETH_H
#define WLED_W5500_ETH_H

/*
 * Wired network over a W5500 SPI Ethernet controller (ESP32-S3 and other ESP32 types without internal EMAC).
 *
 * Built on the Ethernet driver of ESP-IDF (esp_eth + esp_netif). The Arduino class "ETH" of core 2.0.x can only
 * drive the internal EMAC with a RMII PHY, so this class takes its place for the W5500. The link and IP events
 * are the same ARDUINO_EVENT_ETH_* events that the EMAC Ethernet of WLED already uses (WiFiEvent() in network.cpp).
 *
 * Pins and bus settings come from build flags, see const.h (W5500_SCK, W5500_MISO, W5500_MOSI, W5500_CS, W5500_INT,
 * W5500_RST, W5500_SPI_CLOCK_MHZ, W5500_SPI_HOST).
 */

#ifdef WLED_USE_W5500

#include <Arduino.h>
#if !CONFIG_IDF_TARGET_ESP32S3
  #error "WLED_USE_W5500 is only prepared for the ESP32-S3 (SPI host choice, see const.h). Check W5500_SPI_HOST for other chips."
#endif
#include <IPAddress.h>
#include "esp_eth.h"
#include "esp_netif.h"
#include "driver/spi_master.h"

class W5500Class {
public:
  // Starts the controller. The static address is used if ip and gateway are not 0, otherwise DHCP.
  // Returns false (and releases all resources) if the module does not answer or the driver fails.
  bool begin(IPAddress ip, IPAddress gateway, IPAddress subnet, IPAddress dns);

  bool isStarted() const { return _netif != nullptr; }
  bool linkUp() const { return _linkUp; }
  IPAddress localIP();
  IPAddress subnetMask();
  IPAddress gatewayIP();
  void macAddress(uint8_t *mac);   // 6 bytes

private:
  void release();
  bool getIpInfo(esp_netif_ip_info_t &info);

  spi_device_handle_t _spi = nullptr;
  bool _busInit = false;
  esp_netif_t *_netif = nullptr;
  esp_eth_mac_t *_mac = nullptr;
  esp_eth_phy_t *_phy = nullptr;
  esp_eth_handle_t _eth = nullptr;
  esp_eth_netif_glue_handle_t _glue = nullptr;
  uint8_t _addr[6] = {0, 0, 0, 0, 0, 0};
  volatile bool _linkUp = false;
public:
  volatile bool wledSawLink = false;   // WLED's WiFiEvent() has handled the current link-up event (see handleConnection())
private:
  bool _eventsRegistered = false;

  static void onEvent(arduino_event_t *event);
};

extern W5500Class W5500Eth;

#endif // WLED_W5500
#endif
