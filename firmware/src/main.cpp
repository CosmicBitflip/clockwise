#include <Arduino.h>
#include <ESP32-HUB75-MatrixPanel-I2S-DMA.h>
#include <ESP32-HUB75-VirtualMatrixPanel_T.hpp>

// Clockface
#include <Clockface.h>
// Commons
#include <WiFiController.h>
#include <CWDateTime.h>
#include <CWPreferences.h>
#include <CWWebServer.h>
#include <StatusController.h>

#define MIN_BRIGHT_DISPLAY_ON 4
#define MIN_BRIGHT_DISPLAY_OFF 0

#define ESP32_LED_BUILTIN 2

MatrixPanel_I2S_DMA *physical_display = nullptr;
Adafruit_GFX *dma_display = nullptr;

Clockface *clockface;

WiFiController wifi;
CWDateTime cwDateTime;

bool autoBrightEnabled;
long autoBrightMillis = 0;
uint8_t currentBrightSlot = -1;

bool isValidI2SSpeed(uint32_t speed) {
  return speed == 8000000 || speed == 16000000 || speed == 20000000;
}

bool isValidDriver(uint32_t drv) {
  return drv >= 0 && drv <= 5;
}

static Adafruit_GFX* createSingleScanVirtualDisplay(PANEL_CHAIN_TYPE chainType, uint8_t vmodule_rows, uint8_t vmodule_cols, uint8_t panelWidth, uint8_t panelHeight, MatrixPanel_I2S_DMA *physical_display, uint8_t displayRotation)
{
  switch (chainType) {
    case CHAIN_NONE: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_NONE, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_TOP_LEFT_DOWN: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_TOP_LEFT_DOWN, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_TOP_RIGHT_DOWN: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_TOP_RIGHT_DOWN, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_BOTTOM_LEFT_UP: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_BOTTOM_LEFT_UP, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_BOTTOM_RIGHT_UP: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_BOTTOM_RIGHT_UP, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_TOP_LEFT_DOWN_ZZ: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_TOP_LEFT_DOWN_ZZ, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_TOP_RIGHT_DOWN_ZZ: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_TOP_RIGHT_DOWN_ZZ, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_BOTTOM_RIGHT_UP_ZZ: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_BOTTOM_RIGHT_UP_ZZ, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    case CHAIN_BOTTOM_LEFT_UP_ZZ: {
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_BOTTOM_LEFT_UP_ZZ, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
    default: {
      Serial.printf("[WARN] Unknown chain type %d, using CHAIN_TOP_LEFT_DOWN\n", static_cast<int>(chainType));
      auto *virtual_display = new VirtualMatrixPanel_T<CHAIN_TOP_LEFT_DOWN, ScanTypeMapping<SINGLE_SCAN_32PX_HIGH>>(vmodule_rows, vmodule_cols, panelWidth, panelHeight);
      virtual_display->setDisplay(*physical_display);
      virtual_display->setRotation(displayRotation);
      return virtual_display;
    }
  }
}


void displaySetup(bool swapBlueGreen, bool swapBlueRed, uint8_t displayBright, uint8_t displayRotation, uint8_t driver, uint32_t i2cSpeed, uint8_t E_pin)
{
  uint16_t panelWidth = ClockwiseParams::getInstance()->panelWidth;
  uint16_t panelHeight = ClockwiseParams::getInstance()->panelHeight;
  uint8_t chainLength = ClockwiseParams::getInstance()->chainLength;
  bool single_scan = ClockwiseParams::getInstance()->single_scan;

  HUB75_I2S_CFG mxconfig(panelWidth, panelHeight, chainLength);

  if (swapBlueGreen)
  {
    // Swap Blue and Green pins because the panel is RBG instead of RGB.
    mxconfig.gpio.b1 = 26;
    mxconfig.gpio.b2 = 12;
    mxconfig.gpio.g1 = 27;
    mxconfig.gpio.g2 = 13;
  }

  if (swapBlueRed)
  {
    // Swap Blue and Red pins. 
    mxconfig.gpio.b1 = 25;
    mxconfig.gpio.b2 = 14;
    mxconfig.gpio.r1 = 27;
    mxconfig.gpio.r2 = 13;
  }

  if (single_scan) {
    if (panelHeight != 32) {
      Serial.printf("[ERROR] single_scan requires panel height 32, but panelHeight=%d\n", panelHeight);
    }
    mxconfig.gpio.e = E_pin;
    mxconfig.gpio.r2 = -1;
    mxconfig.gpio.g2 = -1;
    mxconfig.gpio.b2 = -1;
  }
  mxconfig.clkphase = false;

  if (isValidDriver(driver)) {
    mxconfig.driver = static_cast<HUB75_I2S_CFG::shift_driver>(driver);
  } else {
    Serial.printf("[ERROR] Invalid driver from config:%d\n", driver);
  }
  if (isValidI2SSpeed(i2cSpeed)) {
    mxconfig.i2sspeed = static_cast<HUB75_I2S_CFG::clk_speed>(i2cSpeed);
  } else {
    Serial.printf("[ERROR] Invalid I2S speed from config:%d\n", i2cSpeed);
  }

  // Display Setup
  mxconfig.single_scan = single_scan;

  physical_display = new MatrixPanel_I2S_DMA(mxconfig);
  bool begin_ok = physical_display->begin();
  if (!begin_ok) {
    Serial.println("[ERROR] MatrixPanel_I2S_DMA::begin() failed");
  }
  physical_display->setBrightness8(displayBright);
  physical_display->clearScreen();

  if (single_scan) {
    // Two 64x32 panels are stacked vertically to form a 64x64 virtual display.
    // Use the selected physical chain type to correct orientation.
    dma_display = createSingleScanVirtualDisplay(static_cast<PANEL_CHAIN_TYPE>(ClockwiseParams::getInstance()->panelChainType), chainLength, 1, panelWidth, panelHeight, physical_display, displayRotation);
  } else {
    physical_display->setRotation(displayRotation);
    dma_display = physical_display;
  }
}

void automaticBrightControl()
{
  if (autoBrightEnabled) {
    if (millis() - autoBrightMillis > 3000)
    {
      int16_t currentValue = analogRead(ClockwiseParams::getInstance()->ldrPin);

      uint16_t ldrMin = ClockwiseParams::getInstance()->autoBrightMin;
      uint16_t ldrMax = ClockwiseParams::getInstance()->autoBrightMax;

      const uint8_t minBright = (currentValue < ldrMin ? MIN_BRIGHT_DISPLAY_OFF : MIN_BRIGHT_DISPLAY_ON);
      uint8_t maxBright = ClockwiseParams::getInstance()->displayBright;

      uint8_t slots = 10; //10 slots
      uint8_t mapLDR = map(currentValue > ldrMax ? ldrMax : currentValue, ldrMin, ldrMax, 1, slots);
      uint8_t mapBright = map(mapLDR, 1, slots, minBright, maxBright);

      // Serial.printf("LDR: %d, mapLDR: %d, Bright: %d\n", currentValue, mapLDR, mapBright);
      if(abs(currentBrightSlot - mapLDR ) >= 2 || mapBright == 0){
           physical_display->setBrightness8(mapBright);
           currentBrightSlot=mapLDR;
          //  Serial.printf("setBrightness: %d , Update currentBrightSlot to %d\n", mapBright, mapLDR);
      }
      autoBrightMillis = millis();
    }
  }
}

void setup()
{
  Serial.begin(115200);
  pinMode(ESP32_LED_BUILTIN, OUTPUT);

  StatusController::getInstance()->blink_led(5, 100);

  ClockwiseParams::getInstance()->load();

  pinMode(ClockwiseParams::getInstance()->ldrPin, INPUT);

  uint8_t driver = ClockwiseParams::getInstance()->driver;
  uint32_t i2cSpeed = ClockwiseParams::getInstance()->i2cSpeed;
  uint8_t E_pin = ClockwiseParams::getInstance()->E_pin;
  
  displaySetup(ClockwiseParams::getInstance()->swapBlueGreen, ClockwiseParams::getInstance()->swapBlueRed, ClockwiseParams::getInstance()->displayBright, ClockwiseParams::getInstance()->displayRotation, driver, i2cSpeed, E_pin);
  clockface = new Clockface(dma_display);

  autoBrightEnabled = (ClockwiseParams::getInstance()->autoBrightMax > 0);

  StatusController::getInstance()->clockwiseLogo();
  delay(1000);

  StatusController::getInstance()->wifiConnecting();
  if (wifi.begin())
  {
    StatusController::getInstance()->ntpConnecting();
    cwDateTime.begin(ClockwiseParams::getInstance()->timeZone.c_str(), 
        ClockwiseParams::getInstance()->use24hFormat, 
        ClockwiseParams::getInstance()->ntpServer.c_str(),
        ClockwiseParams::getInstance()->manualPosix.c_str());
    clockface->setup(&cwDateTime);
  }
}

void loop()
{
  wifi.handleImprovWiFi();

  if (wifi.isConnected())
  {
    ClockwiseWebServer::getInstance()->handleHttpRequest();
    ezt::events();
  }

  if (wifi.connectionSucessfulOnce)
  {
    clockface->update();
  }

  automaticBrightControl();
}
