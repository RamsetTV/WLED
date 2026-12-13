/*
 * LED-Controller board functions
 *
 * Copyright (c) 2026 RamsetTV
 * Licensed under the EUPL-1.2 (the licence of WLED). Usermod for WLED 16.0.1.
 *
 * This usermod controls the following circuits of the LED-Controller boards that no other usermod covers:
 * - Status LEDs: PWM on the gate of the transistor that switches the status LEDs.
 *   A HIGH level switches the LEDs on. Without firmware a pull-down resistor on the board keeps them off.
 * - LEDs of the RJ45 jack (optional, build flag LEDCTRL_LAN_LED_PIN): the pin feeds the anodes of both LEDs, the
 *   Ethernet chip switches their cathodes (link, activity). The pin has its own PWM channel and its own setting
 *   "LAN-LED-brightness", independent of the status LEDs; 0 switches the RJ45 LEDs off completely.
 *   Without firmware the pin is an input and the RJ45 LEDs stay dark.
 * - 12 V fan supply: a HIGH level on the control pin switches the supply off.
 *   Without firmware a pull-down resistor on the board keeps the supply on.
 * - Input voltage: ADC input behind a voltage divider. The measured voltage is multiplied by the divider factor.
 *
 * - Optional second INA226 (group B, build flag LEDCTRL_INA_B_ADDR, normally 0x41): the usermod INA226_v2 measures
 *   group A (0x40); this usermod measures group B and shows it separately in the info panel and over MQTT
 *   (topics <device topic>/groupB_current, groupB_voltage, groupB_power). Without the flag the code is not compiled.
 *   LEDCTRL_INA_B_INVERT=1 inverts the sign of the current (shunt wired the other way round).
 *
 * Settings: page "Usermods", group "LED-Controller". A pin value of -1 switches the function off.
 * JSON API (state object): {"LED-Controller":{"status-LED-brightness":0..255,"LAN-LED-brightness":0..255,
 *   "fan-supply-on":true|false}}
 * Values set through the JSON API are not stored. After a restart the values of the settings page apply.
 */
#include "wled.h"
#include "soc/soc_caps.h"

#ifndef ARDUINO_ARCH_ESP32
  #error The usermod LED_Controller_board supports only ESP32 chips.
#endif

// Default values. The build settings (platformio_override.ini) set the pins of the board.
#ifndef LEDCTRL_LED_DIM_PIN
  #define LEDCTRL_LED_DIM_PIN -1     // status LEDs, PWM output, HIGH = on
#endif
#ifndef LEDCTRL_LED_BRIGHTNESS
  #define LEDCTRL_LED_BRIGHTNESS 32  // 0 = off, 255 = full brightness
#endif
#ifndef LEDCTRL_LAN_LED_PIN
  #define LEDCTRL_LAN_LED_PIN -1     // anodes of the RJ45 jack LEDs, PWM output, HIGH = on
#endif
#ifndef LEDCTRL_LAN_LED_BRIGHTNESS
  #define LEDCTRL_LAN_LED_BRIGHTNESS 32  // 0 = off, 255 = full brightness (low: the jack LEDs are visible at night)
#endif
#ifndef LEDCTRL_FAN_OFF_PIN
  #define LEDCTRL_FAN_OFF_PIN -1     // 12 V fan supply, HIGH = off
#endif
#ifndef LEDCTRL_VIN_PIN
  #define LEDCTRL_VIN_PIN -1         // ADC input of the voltage divider (ADC1 only)
#endif
#ifndef LEDCTRL_VIN_FACTOR
  #define LEDCTRL_VIN_FACTOR 11.0    // (sum of all divider resistors) / (lower resistor)
#endif

#ifdef LEDCTRL_INA_B_ADDR
#ifndef LEDCTRL_INA_B_SHUNT_UOHM
  #define LEDCTRL_INA_B_SHUNT_UOHM 1000   // shunt of group B in micro-ohms (1 mOhm)
#endif
#ifndef LEDCTRL_INA_B_INVERT
  #define LEDCTRL_INA_B_INVERT 0          // 1 = invert the sign of the current
#endif
#endif

class LEDControllerBoardUsermod : public Usermod {

  private:
    // Two neighbouring LEDC channels share one timer. Frequency and resolution are therefore the same
    // as in the usermod PWM_fan (25 kHz, 8 bit), so that the order of the channels does not matter.
    // The status LEDs and the RJ45 jack LEDs each use their own channel (separate brightness settings).
    static constexpr uint32_t ledPwmFreq       = 25000;  // Hz
    static constexpr uint8_t  ledPwmBits       = 8;
    static constexpr unsigned long vinInterval = 2000;   // ms between two voltage measurements
    static constexpr uint8_t  vinSamples       = 16;

    // settings (cfg.json)
    int8_t  ledPin    = LEDCTRL_LED_DIM_PIN;
    uint8_t ledBri    = LEDCTRL_LED_BRIGHTNESS;
    int8_t  lanPin    = LEDCTRL_LAN_LED_PIN;
    uint8_t lanBri    = LEDCTRL_LAN_LED_BRIGHTNESS;
    int8_t  fanPin    = LEDCTRL_FAN_OFF_PIN;
    bool    fanOn     = true;
    int8_t  vinPin    = LEDCTRL_VIN_PIN;
    float   vinFactor = LEDCTRL_VIN_FACTOR;

    // current state
    uint8_t ledBriNow  = LEDCTRL_LED_BRIGHTNESS;
    bool    fanOnNow   = true;
    uint8_t lanBriNow  = LEDCTRL_LAN_LED_BRIGHTNESS;
    uint8_t ledChannel = 255;    // status LEDs
    uint8_t lanChannel = 255;    // RJ45 jack LEDs
    bool    ledReady   = false;
    bool    ledPwmFail = false;  // the pin was free, but no PWM channel could be set up
    bool    lanReady   = false;
    bool    lanPwmFail = false;
    bool    fanReady   = false;
    bool    vinReady   = false;
    float   vinVolts   = -1.0f;
    unsigned long vinLast = 0;
    bool    initDone   = false;

#ifdef LEDCTRL_INA_B_ADDR
    // INA226 registers (datasheet SBOS547C, table 7-1): shunt voltage 2.5 uV/LSB, bus voltage 1.25 mV/LSB
    static constexpr uint8_t  inaRegConfig  = 0x00;
    static constexpr uint8_t  inaRegShunt   = 0x01;
    static constexpr uint8_t  inaRegBus     = 0x02;
    static constexpr uint16_t inaConfigB    = 0x4527;   // 16 averages, 1.1 ms conversion time, continuous shunt and bus
    static constexpr unsigned long inaInterval = 2000;  // ms between two measurements
    bool    inaReady    = false;
    bool    inaOk       = false;                        // last read succeeded
    float   inaAmps     = 0.0f;
    float   inaVolts    = 0.0f;
    float   inaWatts    = 0.0f;
    float   inaAmpsSent = -1000.0f;
    float   inaVoltsSent = -1000.0f;
    float   inaWattsSent = -1000.0f;
    unsigned long inaLast = 0;
#endif

    static const char _name[];
    static const char _ledPin[];
    static const char _ledBri[];
    static const char _lanPin[];
    static const char _lanBri[];
    static const char _fanPin[];
    static const char _fanOn[];
    static const char _vinPin[];
    static const char _vinFactor[];

    void writeLed() {
      if (ledChannel != 255) ledcWrite(ledChannel, ledBriNow);   // 255 = permanently on
    }

    void writeLan() {
      if (lanChannel != 255) ledcWrite(lanChannel, lanBriNow);
    }

    // Reserves the pin and attaches it to its own PWM channel (allocated through the PinManager).
    // Returns false if the pin is not available or if no PWM channel could be set up (then fail = true).
    bool attachLedPin(int8_t pin, uint8_t &channel, bool &fail) {
      fail = false;
      if (pin < 0 || !PinManager::allocatePin(pin, true, PinOwner::UM_Unspecified)) return false;
      channel = PinManager::allocateLedc(1);
      if (channel != 255 && ledcSetup(channel, ledPwmFreq, ledPwmBits) == 0) {   // 0 = setup failed
        PinManager::deallocateLedc(channel, 1);
        channel = 255;
      }
      if (channel == 255) {                              // no PWM: release the pin, the LEDs stay off
        PinManager::deallocatePin(pin, PinOwner::UM_Unspecified);
        fail = true;
        return false;
      }
      ledcAttachPin(pin, channel);
      return true;
    }

    // Detaches the pin and releases its PWM channel.
    void detachLedPin(int8_t pin, uint8_t &channel, uint8_t idleMode) {
      ledcDetachPin(pin);
      pinMode(pin, idleMode);
      PinManager::deallocatePin(pin, PinOwner::UM_Unspecified);
      if (channel != 255) {
        PinManager::deallocateLedc(channel, 1);
        channel = 255;
      }
    }

    void initLed() {
      ledReady = attachLedPin(ledPin, ledChannel, ledPwmFail);
      writeLed();
    }

    void deinitLed() {
      if (ledReady) { ledReady = false; detachLedPin(ledPin, ledChannel, INPUT); }   // pull-down resistor on the board
    }

    void initLan() {
      lanReady = attachLedPin(lanPin, lanChannel, lanPwmFail);
      writeLan();
    }

    void deinitLan() {
      if (lanReady) { lanReady = false; detachLedPin(lanPin, lanChannel, INPUT_PULLDOWN); }   // no resistor on the board
    }

    void writeFan() {
      if (fanReady) digitalWrite(fanPin, fanOnNow ? LOW : HIGH);
    }

    void initFan() {
      if (fanPin < 0 || !PinManager::allocatePin(fanPin, true, PinOwner::UM_Unspecified)) return;
      fanReady = true;
      writeFan();                                        // level first, then output, so that no short pulse occurs
      pinMode(fanPin, OUTPUT);
    }

    void deinitFan() {
      if (!fanReady) return;
      pinMode(fanPin, INPUT);                            // the pull-down resistor switches the supply on
      PinManager::deallocatePin(fanPin, PinOwner::UM_Unspecified);
      fanReady = false;
    }

    void readVin() {
      uint32_t sum = 0;
      for (unsigned i = 0; i < vinSamples; i++) sum += analogReadMilliVolts(vinPin);
      vinVolts = (float)sum / (float)vinSamples / 1000.0f * vinFactor;
      vinLast = millis();
    }

    void initVin() {
      if (vinPin < 0) return;
      int8_t channel = digitalPinToAnalogChannel(vinPin);
      if (channel < 0 || channel >= SOC_ADC_MAX_CHANNEL_NUM) return;   // ADC2 is not usable while Wi-Fi is active
      if (!PinManager::allocatePin(vinPin, false, PinOwner::UM_Unspecified)) return;
      analogSetPinAttenuation(vinPin, ADC_11db);
      vinReady = true;
      readVin();
    }

    void deinitVin() {
      if (!vinReady) return;
      PinManager::deallocatePin(vinPin, PinOwner::UM_Unspecified);
      vinReady = false;
      vinVolts = -1.0f;
    }

#ifdef LEDCTRL_INA_B_ADDR
    bool inaRead16(uint8_t reg, uint16_t &value) {
      Wire.beginTransmission((uint8_t)LEDCTRL_INA_B_ADDR);
      Wire.write(reg);
      if (Wire.endTransmission(false) != 0) return false;
      if (Wire.requestFrom((uint16_t)LEDCTRL_INA_B_ADDR, (uint8_t)2) != 2) return false;
      value = (uint16_t)Wire.read() << 8;
      value |= Wire.read();
      return true;
    }

    bool inaWrite16(uint8_t reg, uint16_t value) {
      Wire.beginTransmission((uint8_t)LEDCTRL_INA_B_ADDR);
      Wire.write(reg);
      Wire.write((uint8_t)(value >> 8));
      Wire.write((uint8_t)(value & 0xFF));
      return Wire.endTransmission() == 0;
    }

    void initIna() {
      inaReady = false;
      if (i2c_sda < 0 || i2c_scl < 0) return;            // I2C bus not set up
      inaReady = inaWrite16(inaRegConfig, inaConfigB);   // no answer: chip missing, the info panel says so
    }

    void readIna() {
      inaLast = millis();
      uint16_t rawShunt, rawBus;
      if (!inaRead16(inaRegShunt, rawShunt) || !inaRead16(inaRegBus, rawBus)) { inaOk = false; return; }
      float shuntMicroVolts = (float)(int16_t)rawShunt * 2.5f;
      float amps = shuntMicroVolts / (float)LEDCTRL_INA_B_SHUNT_UOHM;   // uV / uOhm = A
#if LEDCTRL_INA_B_INVERT
      amps = -amps;
#endif
      inaAmps  = amps;
      inaVolts = (float)rawBus * 0.00125f;
      inaWatts = inaVolts * inaAmps;
      inaOk = true;
    }

#ifndef WLED_DISABLE_MQTT
    void inaPublish(const __FlashStringHelper *name, float &lastSent, float value, float minChange) {
      if (fabsf(lastSent - value) <= minChange) return;
      char topic[MQTT_MAX_TOPIC_LEN + 16];
      snprintf_P(topic, sizeof(topic), PSTR("%s/%s"), mqttDeviceTopic, (const char *)name);
      mqtt->publish(topic, 0, false, String(value).c_str());
      lastSent = value;
    }
#endif
#endif

  public:

    void setup() override {
      initLed();
      initLan();
      initFan();
      initVin();
#ifdef LEDCTRL_INA_B_ADDR
      initIna();
      if (inaReady) readIna();
#endif
      initDone = true;
    }

    void loop() override {
      if (strip.isUpdating()) return;
      if (vinReady && millis() - vinLast >= vinInterval) readVin();
#ifdef LEDCTRL_INA_B_ADDR
      if (inaReady && millis() - inaLast >= inaInterval) {
        readIna();
#ifndef WLED_DISABLE_MQTT
        if (inaOk && WLED_MQTT_CONNECTED) {
          inaPublish(F("groupB_current"), inaAmpsSent, inaAmps, 0.01f);
          inaPublish(F("groupB_voltage"), inaVoltsSent, inaVolts, 0.01f);
          inaPublish(F("groupB_power"), inaWattsSent, inaWatts, 0.1f);
        }
#endif
      }
#endif
    }

#ifdef LEDCTRL_INA_B_ADDR
    void onMqttConnect(bool sessionPresent) override {
      inaAmpsSent = inaVoltsSent = inaWattsSent = -1000.0f;   // publish all values again after a reconnect
    }
#endif

    void addToJsonInfo(JsonObject& root) override {
      JsonObject user = root["u"];
      if (user.isNull()) user = root.createNestedObject("u");

      if (ledPin >= 0) {
        JsonArray info = user.createNestedArray(F("Status LEDs"));
        if (ledReady) {
          info.add((ledBriNow * 100 + 127) / 255);
          info.add(F(" %"));
        } else info.add(ledPwmFail ? F("PWM not available") : F("pin not available"));
      }
      if (lanPin >= 0) {
        JsonArray info = user.createNestedArray(F("RJ45 jack LEDs"));
        if (lanReady) {
          info.add((lanBriNow * 100 + 127) / 255);
          info.add(F(" %"));
        } else info.add(lanPwmFail ? F("PWM not available") : F("pin not available"));
      }
      if (fanPin >= 0) {
        JsonArray info = user.createNestedArray(F("Fan supply 12 V"));
        if (fanReady) info.add(fanOnNow ? F("on") : F("off"));
        else          info.add(F("pin not available"));
      }
#ifdef LEDCTRL_INA_B_ADDR
      {
        const bool ok = inaReady && inaOk;
        JsonArray cur = user.createNestedArray(F("Group B current"));
        JsonArray vol = user.createNestedArray(F("Group B voltage"));
        JsonArray pow = user.createNestedArray(F("Group B power"));
        if (ok) {
          cur.add(roundf(inaAmps * 100.0f) / 100.0f);  cur.add(F(" A"));
          vol.add(roundf(inaVolts * 100.0f) / 100.0f); vol.add(F(" V"));
          pow.add(roundf(inaWatts * 10.0f) / 10.0f);   pow.add(F(" W"));
        } else {
          cur.add(F("INA226 not available"));
          vol.add(F("INA226 not available"));
          pow.add(F("INA226 not available"));
        }
      }
#endif
      if (vinPin >= 0) {
        JsonArray info = user.createNestedArray(F("Input voltage"));
        if (vinReady && vinVolts >= 0.0f) {
          info.add(roundf(vinVolts * 10.0f) / 10.0f);
          info.add(F(" V"));
        } else info.add(F("pin not available"));
      }
    }

    void addToJsonState(JsonObject& root) override {
      if (ledChannel == 255 && lanChannel == 255 && !fanReady) return;
      JsonObject state = root.createNestedObject(FPSTR(_name));
      if (ledChannel != 255) state[FPSTR(_ledBri)] = ledBriNow;
      if (lanChannel != 255) state[FPSTR(_lanBri)] = lanBriNow;
      if (fanReady) state[FPSTR(_fanOn)]  = fanOnNow;
    }

    void readFromJsonState(JsonObject& root) override {
      if (!initDone) return;
      JsonObject state = root[FPSTR(_name)];
      if (state.isNull()) return;
      int bri;
      if (getJsonValue(state[FPSTR(_ledBri)], bri)) {
        ledBriNow = (uint8_t)constrain(bri, 0, 255);
        writeLed();
      }
      if (getJsonValue(state[FPSTR(_lanBri)], bri)) {
        lanBriNow = (uint8_t)constrain(bri, 0, 255);
        writeLan();
      }
      if (state[FPSTR(_fanOn)].is<bool>()) {
        fanOnNow = state[FPSTR(_fanOn)].as<bool>();
        writeFan();
      }
    }

    void addToConfig(JsonObject& root) override {
      JsonObject top = root.createNestedObject(FPSTR(_name));
      top[FPSTR(_ledPin)]    = ledPin;
      top[FPSTR(_ledBri)]    = ledBri;
      top[FPSTR(_lanPin)]    = lanPin;
      top[FPSTR(_lanBri)]    = lanBri;
      top[FPSTR(_fanPin)]    = fanPin;
      top[FPSTR(_fanOn)]     = fanOn;
      top[FPSTR(_vinPin)]    = vinPin;
      top[FPSTR(_vinFactor)] = vinFactor;
    }

    void appendConfigData(Print& uiScript) override {
      uiScript.print(F("addInfo('LED-Controller:status-LED-brightness',1,'status LEDs: 0 = off, 255 = full');"));
      uiScript.print(F("addInfo('LED-Controller:LAN-LED-brightness',1,'RJ45 jack LEDs: 0 = off, 255 = full');"));
      uiScript.print(F("addInfo('LED-Controller:fan-supply-on',1,'12 V supply of the fan connector');"));
      uiScript.print(F("addInfo('LED-Controller:VIN-divider-factor',1,'sum of the divider resistors / lower resistor');"));
    }

    bool readFromConfig(JsonObject& root) override {
      JsonObject top = root[FPSTR(_name)];
      if (top.isNull()) return false;                    // defaults of the build settings apply

      int8_t newLedPin = ledPin;
      int8_t newLanPin = lanPin;
      int8_t newFanPin = fanPin;
      int8_t newVinPin = vinPin;
      int    bri       = ledBri;
      int    lanBriNew = lanBri;
      getJsonValue(top[FPSTR(_ledPin)], newLedPin);
      getJsonValue(top[FPSTR(_lanPin)], newLanPin);
      getJsonValue(top[FPSTR(_fanPin)], newFanPin);
      getJsonValue(top[FPSTR(_vinPin)], newVinPin);
      getJsonValue(top[FPSTR(_ledBri)], bri);
      getJsonValue(top[FPSTR(_lanBri)], lanBriNew);
      getJsonValue(top[FPSTR(_fanOn)], fanOn);
      getJsonValue(top[FPSTR(_vinFactor)], vinFactor);
      ledBri = (uint8_t)constrain(bri, 0, 255);
      if (!(vinFactor > 0.0f)) vinFactor = LEDCTRL_VIN_FACTOR;
      lanBri = (uint8_t)constrain(lanBriNew, 0, 255);
      ledBriNow = ledBri;
      lanBriNow = lanBri;
      fanOnNow  = fanOn;

      if (!initDone) {                                   // first call at boot, before setup()
        ledPin = newLedPin;
        lanPin = newLanPin;
        fanPin = newFanPin;
        vinPin = newVinPin;
      } else {                                           // settings page saved
        if (newLedPin != ledPin) { deinitLed(); ledPin = newLedPin; initLed(); }
        if (newLanPin != lanPin) { deinitLan(); lanPin = newLanPin; initLan(); }
        if (newFanPin != fanPin) { deinitFan(); fanPin = newFanPin; initFan(); }
        if (newVinPin != vinPin) { deinitVin(); vinPin = newVinPin; initVin(); }
        writeLed();
        writeLan();
        writeFan();
        if (vinReady) readVin();
      }
      return !top[FPSTR(_vinFactor)].isNull() && !top[FPSTR(_lanPin)].isNull() && !top[FPSTR(_lanBri)].isNull();   // false: write missing keys
    }
};

const char LEDControllerBoardUsermod::_name[]      PROGMEM = "LED-Controller";
const char LEDControllerBoardUsermod::_ledPin[]    PROGMEM = "status-LED-pin";
const char LEDControllerBoardUsermod::_ledBri[]    PROGMEM = "status-LED-brightness";
const char LEDControllerBoardUsermod::_lanPin[]    PROGMEM = "LAN-LED-pin";
const char LEDControllerBoardUsermod::_lanBri[]    PROGMEM = "LAN-LED-brightness";
const char LEDControllerBoardUsermod::_fanPin[]    PROGMEM = "fan-supply-off-pin";
const char LEDControllerBoardUsermod::_fanOn[]     PROGMEM = "fan-supply-on";
const char LEDControllerBoardUsermod::_vinPin[]    PROGMEM = "VIN-pin";
const char LEDControllerBoardUsermod::_vinFactor[] PROGMEM = "VIN-divider-factor";

static LEDControllerBoardUsermod led_controller_board;
REGISTER_USERMOD(led_controller_board);
