// Copyright (c) 2026 RamsetTV
// Licensed under the EUPL-1.2 (the licence of WLED). Part of the W5500 Ethernet support for WLED 16.0.1.

#include "wled.h"
#include "w5500_eth.h"

#ifdef WLED_USE_W5500

#include <WiFi.h>
#include "esp_system.h"
#include "esp_eth_netif_glue.h"
#include "driver/gpio.h"
#include "src/dependencies/w5500/w5500_glue.h"

bool tcpipInit();   // Arduino core (WiFiGeneric.cpp): esp_netif_init() and start of the network event task, safe to call repeatedly

W5500Class W5500Eth;

// Events of the ESP-IDF Ethernet driver reach this function through the Arduino event system
// (WiFiGeneric forwards ETH_EVENT / IP_EVENT_ETH_GOT_IP). Runs in the Arduino event task.
void W5500Class::onEvent(arduino_event_t *event)
{
  switch (event->event_id) {
    case ARDUINO_EVENT_ETH_CONNECTED:
      W5500Eth._linkUp = true;
      break;
    case ARDUINO_EVENT_ETH_DISCONNECTED:
    case ARDUINO_EVENT_ETH_STOP:
      W5500Eth._linkUp = false;
      W5500Eth.wledSawLink = false;
      break;
    case ARDUINO_EVENT_ETH_GOT_IP:
      // new or changed address (first lease, new lease after a link loss with another address):
      // announce the interfaces (mDNS, UDP listeners, multicast membership) again on the new address
      if (event->event_info.got_ip.ip_changed) interfacesInited = false;
      break;
    default:
      break;
  }
}

bool W5500Class::getIpInfo(esp_netif_ip_info_t &info)
{
  if (!_netif) return false;
  return esp_netif_get_ip_info(_netif, &info) == ESP_OK;
}

IPAddress W5500Class::localIP()
{
  esp_netif_ip_info_t info;
  if (!getIpInfo(info)) return IPAddress();
  return IPAddress(info.ip.addr);
}

IPAddress W5500Class::subnetMask()
{
  esp_netif_ip_info_t info;
  if (!getIpInfo(info)) return IPAddress();
  return IPAddress(info.netmask.addr);
}

IPAddress W5500Class::gatewayIP()
{
  esp_netif_ip_info_t info;
  if (!getIpInfo(info)) return IPAddress();
  return IPAddress(info.gw.addr);
}

void W5500Class::macAddress(uint8_t *mac)
{
  memcpy(mac, _addr, 6);
}

// Releases everything in the reverse order of creation. Safe to call at any stage of begin().
void W5500Class::release()
{
  _linkUp = false;
  if (_eth) esp_eth_stop(_eth);                         // result ignored: fails if not started
  if (_glue) { esp_eth_del_netif_glue(_glue); _glue = nullptr; }   // must happen before uninstall (reference count)
  if (_eth) {
    esp_eth_driver_uninstall(_eth);                     // also calls deinit of PHY and MAC
    _eth = nullptr;
  } else if (_mac) {
    // driver not installed: the MAC may still own the interrupt handler, remove it before the MAC is freed
    gpio_isr_handler_remove((gpio_num_t)W5500_INT);
  }
  if (_mac) { _mac->del(_mac); _mac = nullptr; }        // uninstall does not free MAC and PHY (ESP-IDF 4.4.8)
  if (_phy) { _phy->del(_phy); _phy = nullptr; }
  if (_netif) { esp_netif_destroy(_netif); _netif = nullptr; }
  if (_spi) { spi_bus_remove_device(_spi); _spi = nullptr; }
  if (_busInit) { spi_bus_free((spi_host_device_t)W5500_SPI_HOST); _busInit = false; }
}

bool W5500Class::begin(IPAddress ip, IPAddress gateway, IPAddress subnet, IPAddress dns)
{
  if (_netif) return true;   // already running

  if (W5500_INT < 0 || W5500_CS < 0 || W5500_SCK < 0 || W5500_MOSI < 0 || W5500_MISO < 0) {
    DEBUG_PRINTLN(F("W5500: pins SCK, MOSI, MISO, CS and INT must be set"));
    return false;
  }
  if (!tcpipInit()) {
    DEBUG_PRINTLN(F("W5500: network stack init failed"));
    return false;
  }

  // 1. hardware reset (datasheet W5500 v1.1.0, 5.5.1: RSTn low at least 500 us (TRC), PLL lock at most 1 ms (TPL) after
  //    the release; readiness is checked in step 3 by reading the version register, with a time limit)
  if (W5500_RST >= 0) {
    pinMode(W5500_RST, OUTPUT);
    digitalWrite(W5500_RST, LOW);
    delayMicroseconds(W5500_RESET_LOW_US);
    digitalWrite(W5500_RST, HIGH);
    delay(W5500_RESET_WAIT_MS);
  }

  // 2. SPI bus and device (own host, not the one of flash / PSRAM)
  spi_bus_config_t bus;
  memset(&bus, 0, sizeof(bus));
  bus.mosi_io_num = W5500_MOSI;
  bus.miso_io_num = W5500_MISO;
  bus.sclk_io_num = W5500_SCK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  esp_err_t err = spi_bus_initialize((spi_host_device_t)W5500_SPI_HOST, &bus, SPI_DMA_CH_AUTO);
  if (err != ESP_OK) {
    DEBUG_PRINTF_P(PSTR("W5500: spi_bus_initialize failed (0x%x)\n"), (int)err);
    return false;
  }
  _busInit = true;

  spi_device_interface_config_t dev;
  memset(&dev, 0, sizeof(dev));
  dev.command_bits = 16;   // address phase of the W5500 SPI frame
  dev.address_bits = 8;    // control phase of the W5500 SPI frame
  dev.mode = 0;
  dev.clock_speed_hz = (int)(W5500_SPI_CLOCK_MHZ) * 1000 * 1000;
  dev.spics_io_num = W5500_CS;
  dev.queue_size = 20;
  err = spi_bus_add_device((spi_host_device_t)W5500_SPI_HOST, &dev, &_spi);
  if (err != ESP_OK) {
    DEBUG_PRINTF_P(PSTR("W5500: spi_bus_add_device failed (0x%x)\n"), (int)err);
    _spi = nullptr;
    release();
    return false;
  }

  // 3. is a W5500 connected? The version register of the chip always reads 0x04 (datasheet 4.1, VERSIONR).
  //    Three reads in a row, so that an open MISO line cannot pass the test by chance.
  //    The chip may need a little longer after the reset: retry for up to W5500_READY_TIMEOUT_MS.
  uint8_t version = 0;
  const unsigned long readyStart = millis();
  while (true) {
    int good = 0;
    for (int i = 0; i < 3; i++) {
      err = w5500_glue_read_version(_spi, &version);
      if (err != ESP_OK || version != W5500_CHIP_VERSION) break;
      good++;
    }
    if (good == 3) break;
    if (millis() - readyStart >= W5500_READY_TIMEOUT_MS) break;
    delay(5);
  }
  if (err != ESP_OK || version != W5500_CHIP_VERSION) {
    DEBUG_PRINTF_P(PSTR("W5500: no chip found (SPI result 0x%x, version register 0x%02x)\n"), (int)err, (int)version);
    release();
    return false;
  }

  // 4. interrupt service for the INT pin of the driver (same flags as attachInterrupt() of the Arduino core; if the
  //    service already exists the call returns ESP_ERR_INVALID_STATE, which is fine)
  err = gpio_install_isr_service(0);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    DEBUG_PRINTF_P(PSTR("W5500: gpio_install_isr_service failed (0x%x)\n"), (int)err);
    release();
    return false;
  }

  // 5. network interface with the standard Ethernet settings, host name before the first DHCP request
  esp_netif_config_t netifCfg = ESP_NETIF_DEFAULT_ETH();
  _netif = esp_netif_new(&netifCfg);
  if (!_netif) {
    DEBUG_PRINTLN(F("W5500: esp_netif_new failed"));
    release();
    return false;
  }
  char hostname[64] = {'\0'};
  getWLEDhostname(hostname, sizeof(hostname), true);
  esp_netif_set_hostname(_netif, hostname);

  // 6. MAC (the W5500 module has no address of its own, the one of the ESP32 for Ethernet is used) and PHY
  eth_mac_config_t macCfg = ETH_MAC_DEFAULT_CONFIG();
  macCfg.rx_task_stack_size = W5500_RX_TASK_STACK;
  macCfg.rx_task_prio = W5500_RX_TASK_PRIO;
  eth_phy_config_t phyCfg = ETH_PHY_DEFAULT_CONFIG();
  phyCfg.reset_gpio_num = -1;   // the reset pin is handled above (the default of the driver would pulse GPIO 5, for only 100 us)
  _mac = w5500_glue_new_mac(_spi, W5500_INT, &macCfg);
  _phy = w5500_glue_new_phy(&phyCfg);
  if (!_mac || !_phy) {
    DEBUG_PRINTLN(F("W5500: creating MAC / PHY failed"));
    release();
    return false;
  }
  esp_eth_config_t ethCfg = ETH_DEFAULT_CONFIG(_mac, _phy);
  err = esp_eth_driver_install(&ethCfg, &_eth);
  if (err != ESP_OK) {
    DEBUG_PRINTF_P(PSTR("W5500: esp_eth_driver_install failed (0x%x)\n"), (int)err);
    _eth = nullptr;
    release();
    return false;
  }
  esp_read_mac(_addr, ESP_MAC_ETH);
  err = esp_eth_ioctl(_eth, ETH_CMD_S_MAC_ADDR, _addr);
  if (err != ESP_OK) {
    DEBUG_PRINTF_P(PSTR("W5500: setting the MAC address failed (0x%x)\n"), (int)err);
    release();
    return false;
  }

  // 7. connect driver and network interface, register the event hook, start
  _glue = esp_eth_new_netif_glue(_eth);
  if (!_glue || esp_netif_attach(_netif, _glue) != ESP_OK) {
    DEBUG_PRINTLN(F("W5500: attaching the network interface failed"));
    release();
    return false;
  }
  if (!_eventsRegistered) {
    WiFi.onEvent(W5500Class::onEvent, ARDUINO_EVENT_ETH_CONNECTED);
    WiFi.onEvent(W5500Class::onEvent, ARDUINO_EVENT_ETH_DISCONNECTED);
    WiFi.onEvent(W5500Class::onEvent, ARDUINO_EVENT_ETH_STOP);
    WiFi.onEvent(W5500Class::onEvent, ARDUINO_EVENT_ETH_GOT_IP);
    _eventsRegistered = true;
  }
  // The driver switches the MAC filter of the W5500 on (Sn_MR bit MFEN, esp_eth_mac_w5500.c w5500_setup_default): then only
  // broadcast and frames to the own address are received and multicast (mDNS, E1.31 multicast, IGMP queries) is lost.
  // ETH_CMD_S_PROMISCUOUS clears that bit (emac_w5500_set_promiscuous); lwIP drops frames that are not for it.
  bool promiscuous = true;
  err = esp_eth_ioctl(_eth, ETH_CMD_S_PROMISCUOUS, &promiscuous);
  if (err != ESP_OK) {
    DEBUG_PRINTF_P(PSTR("W5500: switching off the MAC filter failed (0x%x)\n"), (int)err);
    release();
    return false;
  }

  // static address, set before the start: DHCP is only started at the link-up event while the DHCP client status is not 'stopped'
  // (esp_netif_handlers.c, esp_netif_action_connected) and the address is taken over when the link comes up
  if ((uint32_t)ip != 0 && (uint32_t)gateway != 0) {
    esp_err_t e = esp_netif_dhcpc_stop(_netif);
    if (e != ESP_OK && e != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
      DEBUG_PRINTF_P(PSTR("W5500: DHCP client could not be stopped (0x%x)\n"), (int)e);
    } else {
      esp_netif_ip_info_t info;
      info.ip.addr = (uint32_t)ip;
      info.gw.addr = (uint32_t)gateway;
      info.netmask.addr = (uint32_t)subnet;
      if (esp_netif_set_ip_info(_netif, &info) != ESP_OK) {
        DEBUG_PRINTLN(F("W5500: static address could not be set"));
      }
      if ((uint32_t)dns != 0) {
        esp_netif_dns_info_t d;
        memset(&d, 0, sizeof(d));
        d.ip.type = ESP_IPADDR_TYPE_V4;
        d.ip.u_addr.ip4.addr = (uint32_t)dns;
        esp_netif_set_dns_info(_netif, ESP_NETIF_DNS_MAIN, &d);
      }
    }
  }

  err = esp_eth_start(_eth);
  if (err != ESP_OK) {
    DEBUG_PRINTF_P(PSTR("W5500: esp_eth_start failed (0x%x)\n"), (int)err);
    release();
    return false;
  }

  DEBUG_PRINTF_P(PSTR("W5500: started, MAC %02x:%02x:%02x:%02x:%02x:%02x\n"), MAC2STR(_addr));
  return true;
}

#endif // WLED_USE_W5500
