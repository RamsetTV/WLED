/*
 * LED-Controller board functions
 *
 * Copyright (c) 2026 RamsetTV
 * Licensed under the EUPL-1.2 (the licence of WLED). Usermod for WLED 16.0.1.
 *
 * This usermod controls three circuits of the LED-Controller boards that no other usermod covers:
 * - Status LEDs: PWM on the gate of the transistor that switches the status LEDs.
 *   A HIGH level switches the LEDs on. Without firmware a pull-down resistor on the board keeps them off.
 * - 12 V fan supply: a HIGH level on the control pin switches the supply off.
 *   Without firmware a pull-down resistor on the board keeps the supply on.
 * - Input voltage: ADC input behind a voltage divider. The measured voltage is multiplied by the divider factor.
 *
 * Settings: page "Usermods", group "LED-Controller". A pin value of -1 switches the function off.
 * JSON API (state object): {"LED-Controller":{"status-LED-brightness":0..255,"fan-supply-on":true|false}}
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
#ifndef LEDCTRL_FAN_OFF_PIN
  #define LEDCTRL_FAN_OFF_PIN -1     // 12 V fan supply, HIGH = off
#endif
#ifndef LEDCTRL_VIN_PIN
  #define LEDCTRL_VIN_PIN -1         // ADC input of the voltage divider (ADC1 only)
#endif
#ifndef LEDCTRL_VIN_FACTOR
  #define LEDCTRL_VIN_FACTOR 11.0    // (sum of all divider resistors) / (lower resistor)
#endif

class LEDControllerBoardUsermod : public Usermod {

  private:
    // Two neighbouring LEDC channels share one timer. Frequency and resolution are therefore the same
    // as in the usermod PWM_fan (25 kHz, 8 bit), so that the order of the channels does not matter.
    static constexpr uint32_t ledPwmFreq       = 25000;  // Hz
    static constexpr uint8_t  ledPwmBits       = 8;
    static constexpr unsigned long vinInterval = 2000;   // ms between two voltage measurements
    static constexpr uint8_t  vinSamples       = 16;

    // settings (cfg.json)
    int8_t  ledPin    = LEDCTRL_LED_DIM_PIN;
    uint8_t ledBri    = LEDCTRL_LED_BRIGHTNESS;
    int8_t  fanPin    = LEDCTRL_FAN_OFF_PIN;
    bool    fanOn     = true;
    int8_t  vinPin    = LEDCTRL_VIN_PIN;
    float   vinFactor = LEDCTRL_VIN_FACTOR;

    // current state
    uint8_t ledBriNow  = LEDCTRL_LED_BRIGHTNESS;
    bool    fanOnNow   = true;
    uint8_t ledChannel = 255;
    bool    ledReady   = false;
    bool    ledPwmFail = false;  // the pin was free, but no PWM channel could be set up
    bool    fanReady   = false;
    bool    vinReady   = false;
    float   vinVolts   = -1.0f;
    unsigned long vinLast = 0;
    bool    initDone   = false;

    static const char _name[];
    static const char _ledPin[];
    static const char _ledBri[];
    static const char _fanPin[];
    static const char _fanOn[];
    static const char _vinPin[];
    static const char _vinFactor[];

    void writeLed() {
      if (ledReady) ledcWrite(ledChannel, ledBriNow);    // 255 = permanently on
    }

    void initLed() {
      ledPwmFail = false;
      if (ledPin < 0 || !PinManager::allocatePin(ledPin, true, PinOwner::UM_Unspecified)) return;
      ledChannel = PinManager::allocateLedc(1);
      if (ledChannel != 255 && ledcSetup(ledChannel, ledPwmFreq, ledPwmBits) == 0) {   // 0 = setup failed
        PinManager::deallocateLedc(ledChannel, 1);
        ledChannel = 255;
      }
      if (ledChannel == 255) {                           // no PWM: release the pin, the pull-down resistor keeps the LEDs off
        PinManager::deallocatePin(ledPin, PinOwner::UM_Unspecified);
        ledPwmFail = true;
        return;
      }
      ledcAttachPin(ledPin, ledChannel);
      ledReady = true;
      writeLed();
    }

    void deinitLed() {
      if (!ledReady) return;
      ledcDetachPin(ledPin);
      pinMode(ledPin, INPUT);                            // the pull-down resistor switches the LEDs off
      PinManager::deallocateLedc(ledChannel, 1);
      PinManager::deallocatePin(ledPin, PinOwner::UM_Unspecified);
      ledChannel = 255;
      ledReady = false;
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

  public:

    void setup() override {
      initLed();
      initFan();
      initVin();
      initDone = true;
    }

    void loop() override {
      if (!vinReady || strip.isUpdating()) return;
      if (millis() - vinLast < vinInterval) return;
      readVin();
    }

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
      if (fanPin >= 0) {
        JsonArray info = user.createNestedArray(F("Fan supply 12 V"));
        if (fanReady) info.add(fanOnNow ? F("on") : F("off"));
        else          info.add(F("pin not available"));
      }
      if (vinPin >= 0) {
        JsonArray info = user.createNestedArray(F("Input voltage"));
        if (vinReady && vinVolts >= 0.0f) {
          info.add(roundf(vinVolts * 10.0f) / 10.0f);
          info.add(F(" V"));
        } else info.add(F("pin not available"));
      }
    }

    void addToJsonState(JsonObject& root) override {
      if (!ledReady && !fanReady) return;
      JsonObject state = root.createNestedObject(FPSTR(_name));
      if (ledReady) state[FPSTR(_ledBri)] = ledBriNow;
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
      if (state[FPSTR(_fanOn)].is<bool>()) {
        fanOnNow = state[FPSTR(_fanOn)].as<bool>();
        writeFan();
      }
    }

    void addToConfig(JsonObject& root) override {
      JsonObject top = root.createNestedObject(FPSTR(_name));
      top[FPSTR(_ledPin)]    = ledPin;
      top[FPSTR(_ledBri)]    = ledBri;
      top[FPSTR(_fanPin)]    = fanPin;
      top[FPSTR(_fanOn)]     = fanOn;
      top[FPSTR(_vinPin)]    = vinPin;
      top[FPSTR(_vinFactor)] = vinFactor;
    }

    void appendConfigData(Print& uiScript) override {
      uiScript.print(F("addInfo('LED-Controller:status-LED-brightness',1,'0 = off, 255 = full');"));
      uiScript.print(F("addInfo('LED-Controller:fan-supply-on',1,'12 V supply of the fan connector');"));
      uiScript.print(F("addInfo('LED-Controller:VIN-divider-factor',1,'sum of the divider resistors / lower resistor');"));
    }

    bool readFromConfig(JsonObject& root) override {
      JsonObject top = root[FPSTR(_name)];
      if (top.isNull()) return false;                    // defaults of the build settings apply

      int8_t newLedPin = ledPin;
      int8_t newFanPin = fanPin;
      int8_t newVinPin = vinPin;
      int    bri       = ledBri;
      getJsonValue(top[FPSTR(_ledPin)], newLedPin);
      getJsonValue(top[FPSTR(_fanPin)], newFanPin);
      getJsonValue(top[FPSTR(_vinPin)], newVinPin);
      getJsonValue(top[FPSTR(_ledBri)], bri);
      getJsonValue(top[FPSTR(_fanOn)], fanOn);
      getJsonValue(top[FPSTR(_vinFactor)], vinFactor);
      ledBri = (uint8_t)constrain(bri, 0, 255);
      if (!(vinFactor > 0.0f)) vinFactor = LEDCTRL_VIN_FACTOR;
      ledBriNow = ledBri;
      fanOnNow  = fanOn;

      if (!initDone) {                                   // first call at boot, before setup()
        ledPin = newLedPin;
        fanPin = newFanPin;
        vinPin = newVinPin;
      } else {                                           // settings page saved
        if (newLedPin != ledPin) { deinitLed(); ledPin = newLedPin; initLed(); }
        if (newFanPin != fanPin) { deinitFan(); fanPin = newFanPin; initFan(); }
        if (newVinPin != vinPin) { deinitVin(); vinPin = newVinPin; initVin(); }
        writeLed();
        writeFan();
        if (vinReady) readVin();
      }
      return !top[FPSTR(_vinFactor)].isNull();
    }
};

const char LEDControllerBoardUsermod::_name[]      PROGMEM = "LED-Controller";
const char LEDControllerBoardUsermod::_ledPin[]    PROGMEM = "status-LED-pin";
const char LEDControllerBoardUsermod::_ledBri[]    PROGMEM = "status-LED-brightness";
const char LEDControllerBoardUsermod::_fanPin[]    PROGMEM = "fan-supply-off-pin";
const char LEDControllerBoardUsermod::_fanOn[]     PROGMEM = "fan-supply-on";
const char LEDControllerBoardUsermod::_vinPin[]    PROGMEM = "VIN-pin";
const char LEDControllerBoardUsermod::_vinFactor[] PROGMEM = "VIN-divider-factor";

static LEDControllerBoardUsermod led_controller_board;
REGISTER_USERMOD(led_controller_board);
