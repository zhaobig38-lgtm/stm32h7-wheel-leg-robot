#include <Arduino.h>
#include <NimBLEDevice.h>

/*
 * ESP32-C3 BLE gamepad receiver for STM32 UART10.
 *
 * Wiring:
 *   ESP32 GPIO20 (TX) -> STM32 UART10_RX / PE2
 *   ESP32 GND         -> STM32 GND
 *
 * GPIO20/GPIO21 follow the ESP32C3 SuperMini UART note in the local manual.
 */

static constexpr int STM32_UART_TX_PIN = 20;
static constexpr int STM32_UART_RX_PIN = 21;  // Unused, kept for Serial1 init.
static constexpr uint32_t STM32_UART_BAUD = 115200;
static constexpr uint32_t DEBUG_BAUD = 9600;
static constexpr uint32_t SEND_PERIOD_MS = 20;
static constexpr uint32_t SCAN_PERIOD_MS = 5000;

static constexpr uint8_t FRAME_HEADER = 0xA5;
static constexpr uint8_t FRAME_TAIL = 0x7D;
static constexpr size_t FRAME_SIZE = 8;

static constexpr int AXIS_DEADZONE = 8;
static constexpr bool DEBUG_RAW_HID = true;
static constexpr bool DEBUG_DECODED_STATE = true;
static constexpr bool MATCH_ANY_HID_GAMEPAD = true;
static const char* TARGET_ADDRESS = "";  // Optional: "aa:bb:cc:dd:ee:ff".

// STM32 command values carried in frame[1].
// The STM32 code treats rev_data.key as one command value, not a button bitmask,
// so this transmitter sends only the highest-priority pressed command.
static constexpr uint8_t KEY_NONE = 0;
static constexpr uint8_t KEY_START = 1;       // Menu: enable/start.
static constexpr uint8_t KEY_PREJUMP = 2;     // View: prepare jump.
static constexpr uint8_t KEY_JUMP = 4;        // A: jump.
static constexpr uint8_t KEY_ROLL_ZERO = 8;   // B: reset roll zero.
static constexpr uint8_t KEY_AUTOLEG = 16;    // X: toggle auto leg length.
static constexpr uint8_t KEY_AUTOTURN = 32;   // Y: toggle auto turn.
static constexpr uint8_t KEY_FASTTURN = 64;   // LB: toggle fast turn.
static constexpr uint8_t KEY_MOVEJUMP = 128;  // RB: move jump.

// GameSir T4n Lite / Nova Lite in Home+B Xbox BLE mode, measured from HID data:
//   A=0001, B=0002, X=0008, Y=0010, LB=0040, RB=0080,
//   View=0400, Menu=0800.
static constexpr uint16_t BTN_A = 0x0001;
static constexpr uint16_t BTN_B = 0x0002;
static constexpr uint16_t BTN_X = 0x0008;
static constexpr uint16_t BTN_Y = 0x0010;
static constexpr uint16_t BTN_LB = 0x0040;
static constexpr uint16_t BTN_RB = 0x0080;
static constexpr uint16_t BTN_VIEW = 0x0400;
static constexpr uint16_t BTN_MENU = 0x0800;

HardwareSerial Stm32Serial(1);

static NimBLEUUID hidServiceUuid((uint16_t)0x1812);
static NimBLEUUID hidReportUuid((uint16_t)0x2A4D);
static const NimBLEAdvertisedDevice* targetDevice = nullptr;
static NimBLEClient* gamepadClient = nullptr;
static bool shouldConnect = false;
static bool gamepadConnected = false;

struct GamepadState {
  int8_t leftX = 0;
  int8_t leftY = 0;
  int8_t rightX = 0;
  int8_t rightY = 0;
  uint16_t buttons = 0;
  uint8_t leftTrigger = 0;
  uint8_t rightTrigger = 0;
  uint32_t lastReportMs = 0;
};

static volatile bool reportPending = false;
static GamepadState latestState;
static uint32_t lastSendMs = 0;
static uint32_t lastRawPrintMs = 0;
static uint32_t lastStatePrintMs = 0;

static int8_t clampAxis(int value) {
  if (value > 100) return 100;
  if (value < -100) return -100;
  if (abs(value) < AXIS_DEADZONE) return 0;
  return static_cast<int8_t>(value);
}

static int8_t axisFromU8(uint8_t value) {
  return clampAxis(((int)value - 128) * 100 / 127);
}

static int8_t axisFromU16(uint16_t value) {
  return clampAxis(((int32_t)value - 32768) * 100 / 32767);
}

static uint16_t readLe16(const uint8_t* data) {
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void printRawReport(const uint8_t* data, size_t length) {
  if (!DEBUG_RAW_HID || millis() - lastRawPrintMs < 500) return;

  lastRawPrintMs = millis();
  Serial.print("HID:");
  for (size_t i = 0; i < length; i++) {
    Serial.printf(" %02X", data[i]);
  }
  Serial.println();
}

static bool parseXboxLikeReport(const uint8_t* data, size_t length, GamepadState* out) {
  size_t base = 0;

  if (length >= 13 && data[0] <= 0x0F) {
    base = 1;  // Report ID.
  }
  if (length < base + 12) return false;

  out->buttons = (uint16_t)data[base] | ((uint16_t)data[base + 1] << 8);
  out->leftTrigger = data[base + 2];
  out->rightTrigger = data[base + 3];
  out->leftX = axisFromU16(readLe16(&data[base + 4]));
  out->leftY = axisFromU16(readLe16(&data[base + 6]));
  out->rightX = axisFromU16(readLe16(&data[base + 8]));
  out->rightY = axisFromU16(readLe16(&data[base + 10]));
  return true;
}

static bool parseXboxBle16Report(const uint8_t* data, size_t length, GamepadState* out) {
  if (length != 16) return false;

  out->leftX = axisFromU16(readLe16(&data[0]));
  out->leftY = axisFromU16(readLe16(&data[2]));
  out->rightX = axisFromU16(readLe16(&data[4]));
  out->rightY = axisFromU16(readLe16(&data[6]));
  out->leftTrigger = (uint8_t)(readLe16(&data[8]) >> 2);
  out->rightTrigger = (uint8_t)(readLe16(&data[10]) >> 2);
  out->buttons = (uint16_t)data[13] | ((uint16_t)data[14] << 8);
  return true;
}

static bool parseGeneric8BitReport(const uint8_t* data, size_t length, GamepadState* out) {
  size_t base = 0;

  if (length >= 9 && data[0] <= 0x0F) {
    base = 1;  // Report ID.
  }
  if (length < base + 6) return false;

  out->leftX = axisFromU8(data[base]);
  out->leftY = axisFromU8(data[base + 1]);
  out->rightX = axisFromU8(data[base + 2]);
  out->rightY = axisFromU8(data[base + 3]);
  out->buttons = (uint16_t)data[base + 4] | ((uint16_t)data[base + 5] << 8);
  out->leftTrigger = 0;
  out->rightTrigger = 0;
  return true;
}

static bool parseHidReport(const uint8_t* data, size_t length, GamepadState* out) {
  GamepadState parsed;

  if (parseXboxBle16Report(data, length, &parsed)) {
    parsed.lastReportMs = millis();
    *out = parsed;
    return true;
  }

  if (length >= 13 && parseXboxLikeReport(data, length, &parsed)) {
    parsed.lastReportMs = millis();
    *out = parsed;
    return true;
  }

  if (parseGeneric8BitReport(data, length, &parsed)) {
    parsed.lastReportMs = millis();
    *out = parsed;
    return true;
  }

  return false;
}

static uint8_t makeMainControllerKey(uint16_t buttons) {
  // Command priority when multiple buttons are held at the same time.
  if (buttons & BTN_MENU) return KEY_START;
  if (buttons & BTN_VIEW) return KEY_PREJUMP;
  if (buttons & BTN_A) return KEY_JUMP;
  if (buttons & BTN_B) return KEY_ROLL_ZERO;
  if (buttons & BTN_X) return KEY_AUTOLEG;
  if (buttons & BTN_Y) return KEY_AUTOTURN;
  if (buttons & BTN_LB) return KEY_FASTTURN;
  if (buttons & BTN_RB) return KEY_MOVEJUMP;
  return KEY_NONE;
}

static void printDecodedState(const GamepadState& state) {
  if (!DEBUG_DECODED_STATE || millis() - lastStatePrintMs < 500) return;

  lastStatePrintMs = millis();
  Serial.printf("PAD: lx=%d ly=%d rx=%d ry=%d lt=%u rt=%u btn=%04X key=%u\n",
                state.leftX,
                state.leftY,
                state.rightX,
                state.rightY,
                state.leftTrigger,
                state.rightTrigger,
                state.buttons,
                makeMainControllerKey(state.buttons));
}

static uint8_t checksumFrame(const uint8_t* frame) {
  uint8_t sum = 0;
  for (size_t i = 0; i < FRAME_SIZE - 2; i++) {
    sum += frame[i];
  }
  return sum;
}

static void sendFrame() {
  GamepadState state;

  noInterrupts();
  state = latestState;
  reportPending = false;
  interrupts();

  // UART frame to STM32:
  //   A5 key turn front roll leg checksum 7D
  // Axes are signed int8_t values packed into uint8_t bytes.
  uint8_t frame[FRAME_SIZE] = {
    FRAME_HEADER,
    makeMainControllerKey(state.buttons),
    (uint8_t)state.rightX,  // turn
    (uint8_t)state.leftY,   // front/back
    (uint8_t)state.leftX,   // roll
    (uint8_t)(-state.rightY), // leg length
    0,
    FRAME_TAIL
  };

  frame[6] = checksumFrame(frame);
  Stm32Serial.write(frame, FRAME_SIZE);
}

static void hidNotifyCallback(NimBLERemoteCharacteristic* characteristic,
                              uint8_t* data,
                              size_t length,
                              bool isNotify) {
  (void)characteristic;
  (void)isNotify;

  printRawReport(data, length);

  GamepadState parsed;
  if (!parseHidReport(data, length, &parsed)) {
    return;
  }

  printDecodedState(parsed);

  noInterrupts();
  latestState = parsed;
  reportPending = true;
  interrupts();
}

static bool nameLooksLikeGamepad(const std::string& name) {
  return name.find("GameSir") != std::string::npos
      || name.find("Nova") != std::string::npos
      || name.find("T4") != std::string::npos
      || name.find("Xbox Wireless Controller") != std::string::npos;
}

static bool matchesConfiguredAddress(const NimBLEAdvertisedDevice* device) {
  return TARGET_ADDRESS[0] != '\0'
      && device->getAddress().toString() == std::string(TARGET_ADDRESS);
}

static void printHexString(const std::string& data) {
  for (char value : data) {
    Serial.printf(" %02X", (uint8_t)value);
  }
}

static void printAdvertisedDevice(const NimBLEAdvertisedDevice* device) {
  Serial.printf("Scan: name='%s', address=%s, rssi=%d, hid=%u, service=%u, serviceData=%u\n",
                device->getName().c_str(),
                device->getAddress().toString().c_str(),
                device->getRSSI(),
                device->isAdvertisingService(hidServiceUuid) ? 1 : 0,
                device->getServiceUUIDCount(),
                device->getServiceDataCount());

  for (uint8_t i = 0; i < device->getServiceUUIDCount(); i++) {
    Serial.printf("  service[%u]=%s\n",
                  i,
                  device->getServiceUUID(i).toString().c_str());
  }

  for (uint8_t i = 0; i < device->getServiceDataCount(); i++) {
    std::string serviceData = device->getServiceData(i);
    Serial.printf("  serviceData[%u]=%s len=%u data:",
                  i,
                  device->getServiceDataUUID(i).toString().c_str(),
                  (unsigned)serviceData.length());
    printHexString(serviceData);
    Serial.println();
  }
}

static bool isTargetGamepad(const NimBLEAdvertisedDevice* device) {
  std::string name = device->getName();

  return matchesConfiguredAddress(device)
      || nameLooksLikeGamepad(name)
      || (MATCH_ANY_HID_GAMEPAD && device->isAdvertisingService(hidServiceUuid));
}

class ScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
    bool target = isTargetGamepad(advertisedDevice);
    static uint32_t lastScanPrintMs = 0;

    if (target || millis() - lastScanPrintMs >= 1000) {
      lastScanPrintMs = millis();
      printAdvertisedDevice(advertisedDevice);
    }

    if (target) {
      Serial.println("Target gamepad candidate found");
      targetDevice = advertisedDevice;
      shouldConnect = true;
      NimBLEDevice::getScan()->stop();
    }
  }

  void onScanEnd(const NimBLEScanResults& results, int reason) override {
    (void)results;
    Serial.printf("Scan ended: %d\n", reason);
    if (!gamepadConnected && !shouldConnect) {
      NimBLEDevice::getScan()->start(SCAN_PERIOD_MS, false, true);
    }
  }
};

class ClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* client) override {
    (void)client;
    gamepadConnected = true;
    Serial.println("Gamepad connected");
  }

  void onDisconnect(NimBLEClient* client, int reason) override {
    (void)client;
    gamepadConnected = false;
    Serial.printf("Gamepad disconnected: %d\n", reason);
    NimBLEDevice::getScan()->start(SCAN_PERIOD_MS, false, true);
  }
};

static ScanCallbacks scanCallbacks;
static ClientCallbacks clientCallbacks;

static bool subscribeHidReports(NimBLEClient* client) {
  NimBLERemoteService* hidService = client->getService(hidServiceUuid);
  if (hidService == nullptr) {
    Serial.println("HID service not found");
    return false;
  }

  const std::vector<NimBLERemoteCharacteristic*>& characteristics =
      hidService->getCharacteristics(true);

  size_t subscribed = 0;
  for (NimBLERemoteCharacteristic* chr : characteristics) {
    if (chr->getUUID().equals(hidReportUuid) && chr->canNotify()) {
      Serial.printf("Subscribe report characteristic: %s\n",
                    chr->getUUID().toString().c_str());
      if (chr->subscribe(true, hidNotifyCallback)) {
        subscribed++;
      }
    }
  }

  Serial.printf("Subscribed reports: %u\n", (unsigned)subscribed);
  return subscribed > 0;
}

static bool connectToGamepad() {
  if (targetDevice == nullptr) return false;

  Serial.printf("Connecting to %s (%s)\n",
                targetDevice->getAddress().toString().c_str(),
                targetDevice->getName().c_str());

  if (gamepadClient == nullptr) {
    gamepadClient = NimBLEDevice::createClient();
    gamepadClient->setClientCallbacks(&clientCallbacks, false);
    gamepadClient->setConnectionParams(6, 12, 0, 100);
    gamepadClient->setConnectTimeout(10000);
  }

  if (!gamepadClient->connect(targetDevice)) {
    Serial.println("Connect failed");
    return false;
  }

  gamepadClient->secureConnection();

  if (!subscribeHidReports(gamepadClient)) {
    gamepadClient->disconnect();
    return false;
  }

  return true;
}

void setup() {
  Serial.begin(DEBUG_BAUD);
  delay(300);
  Serial.println("ESP32C3 GameSir BLE receiver");

  Stm32Serial.begin(STM32_UART_BAUD, SERIAL_8N1,
                    STM32_UART_RX_PIN, STM32_UART_TX_PIN);

  NimBLEDevice::init("ESP32C3-Gamepad-RX");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCallbacks, false);
  scan->setActiveScan(true);
  scan->setInterval(45);
  scan->setWindow(30);
  scan->start(SCAN_PERIOD_MS, false, true);
}

void loop() {
  if (shouldConnect) {
    shouldConnect = false;
    if (!connectToGamepad()) {
      NimBLEDevice::getScan()->start(SCAN_PERIOD_MS, false, true);
    }
  }

  if (millis() - lastSendMs >= SEND_PERIOD_MS) {
    lastSendMs = millis();
    sendFrame();
  }

  delay(1);
}
