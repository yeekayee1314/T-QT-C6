#include "BleMouseService.h"

#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <NimBLEUtils.h>

namespace ble {
namespace {

constexpr uint8_t kLeftButton = 0x01;
constexpr uint8_t kRightButton = 0x02;
constexpr uint8_t kMouseReportId = 0x01;
constexpr uint8_t kKeyboardReportId = 0x02;

uint8_t kComboReportMap[] = {
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
    0x85, kMouseReportId,
    0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01,
    0x95, 0x03, 0x75, 0x01, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x05, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,
    0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
    0xC0, 0xC0,
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,
    0x85, kKeyboardReportId,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65,
    0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xC0
};

struct __attribute__((packed)) MouseReport {
  uint8_t buttons;
  int8_t x;
  int8_t y;
  int8_t wheel;
};

int16_t saturatedAdd(int16_t current, int8_t delta) {
  const int32_t sum = static_cast<int32_t>(current) + delta;
  return static_cast<int16_t>(constrain(sum, -1024, 1024));
}

int8_t reportDelta(int16_t pending) {
  return static_cast<int8_t>(constrain(pending, -127, 127));
}

}  // namespace

class BleMouseService::ServerCallbacks : public NimBLEServerCallbacks {
 public:
  explicit ServerCallbacks(BleMouseService& owner) : owner_(owner) {}

  void onConnect(NimBLEServer* server, NimBLEConnInfo& connection) override {
    (void)server;
    owner_.linkConnected_.store(true);
    owner_.ready_.store(false);
    owner_.connectionHandle_.store(connection.getConnHandle());
    owner_.updateReportInterval(connection);
    if (connection.isEncrypted()) {
      owner_.ready_.store(true);
    }
    int securityRc = 0;
    NimBLEDevice::startSecurity(connection.getConnHandle(), &securityRc);
  }

  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int reason) override {
    (void)reason;
    owner_.buttons_.store(0);
    owner_.ready_.store(false);
    owner_.linkConnected_.store(false);
    owner_.connectionHandle_.store(0xFFFF);
    portENTER_CRITICAL(&owner_.pendingMux_);
    owner_.pendingX_ = 0;
    owner_.pendingY_ = 0;
    owner_.pendingWheel_ = 0;
    owner_.buttonQueueSize_ = 0;
    owner_.reportDirty_ = false;
    owner_.forceReport_ = false;
    portEXIT_CRITICAL(&owner_.pendingMux_);
    owner_.consecutiveNotifyFailures_.store(0);
    NimBLEDevice::startAdvertising();
  }

  void onAuthenticationComplete(NimBLEConnInfo& connection) override {
    const bool encrypted = connection.isEncrypted();
    owner_.ready_.store(encrypted);
    if (!encrypted) {
      NimBLEDevice::getServer()->disconnect(connection.getConnHandle());
    }
  }

  void onConnParamsUpdate(NimBLEConnInfo& connection) override {
    owner_.updateReportInterval(connection);
  }

 private:
  BleMouseService& owner_;
};

BleMouseService::BleMouseService() = default;

BleMouseService::~BleMouseService() {
  if (reportTask_ != nullptr) {
    vTaskDelete(reportTask_);
    reportTask_ = nullptr;
  }
  delete callbacks_;
}

bool BleMouseService::begin(const char* deviceName) {
  NimBLEDevice::init(deviceName);
  NimBLEDevice::setPower(8);
  NimBLEDevice::setDefaultPhy(BLE_GAP_LE_PHY_1M_MASK, BLE_GAP_LE_PHY_1M_MASK);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  NimBLEDevice::setSecurityAuth(true, false, true);

  server_ = NimBLEDevice::createServer();
  if (server_ == nullptr) return false;

  callbacks_ = new ServerCallbacks(*this);
  server_->setCallbacks(callbacks_);

  hid_ = new NimBLEHIDDevice(server_);
  hid_->setManufacturer("LILYGO");
  hid_->setPnp(0x02, 0x303A, 0x4001, 0x0100);
  hid_->setHidInfo(0x00, 0x01);
  hid_->setReportMap(kComboReportMap, sizeof(kComboReportMap));
  hid_->setBatteryLevel(100);
  inputReport_ = hid_->getInputReport(kMouseReportId);
  keyboardReport_ = hid_->getInputReport(kKeyboardReportId);

  hid_->startServices();

  NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
  advertising->setName(deviceName);
  // 改為 HID_KEYBOARD 外觀，令小米盒子 (Android TV) 同時啟用鍵盤方向鍵與滑鼠驅動
  advertising->setAppearance(HID_KEYBOARD);
  advertising->addServiceUUID(hid_->getHidService()->getUUID());
  advertising->setPreferredParams(16, 32);
  advertising->enableScanResponse(true);
  if (!advertising->start()) return false;

  return xTaskCreate(reportTaskEntry, "ble_report", 4096, this, 2, &reportTask_) == pdPASS;
}

bool BleMouseService::ready() const { return ready_.load(); }
bool BleMouseService::linkConnected() const { return linkConnected_.load(); }

void BleMouseService::forceReconnect() {
  const uint16_t handle = connectionHandle_.load();
  if (server_ != nullptr && handle != 0xFFFF) {
    server_->disconnect(handle);
  } else {
    NimBLEDevice::startAdvertising();
  }
}

void BleMouseService::move(int8_t dx, int8_t dy, int8_t wheel) {
  portENTER_CRITICAL(&pendingMux_);
  pendingX_ = saturatedAdd(pendingX_, dx);
  pendingY_ = saturatedAdd(pendingY_, dy);
  pendingWheel_ = saturatedAdd(pendingWheel_, wheel);
  reportDirty_ = true;
  portEXIT_CRITICAL(&pendingMux_);
  wakeReportTask();
}

void BleMouseService::pressLeft() { setButton(kLeftButton, true); }
void BleMouseService::releaseLeft() { setButton(kLeftButton, false); }
void BleMouseService::pressRight() { setButton(kRightButton, true); }
void BleMouseService::releaseRight() { setButton(kRightButton, false); }

void BleMouseService::sendKey(uint8_t keycode) {
  if (!ready_.load() || keyboardReport_ == nullptr) return;
  uint8_t report[8] = {0, 0, keycode, 0, 0, 0, 0, 0};
  keyboardReport_->setValue(report, sizeof(report));
  keyboardReport_->notify();
  vTaskDelay(pdMS_TO_TICKS(20));
  uint8_t empty[8] = {0};
  keyboardReport_->setValue(empty, sizeof(empty));
  keyboardReport_->notify();
}

void BleMouseService::releaseAll() {
  if (buttons_.exchange(0) == 0) return;
  portENTER_CRITICAL(&pendingMux_);
  reportDirty_ = true;
  forceReport_ = true;
  enqueueButtonState(0);
  portEXIT_CRITICAL(&pendingMux_);
  wakeReportTask();
}

void BleMouseService::setButton(uint8_t mask, bool pressed) {
  uint8_t prev = buttons_.load();
  uint8_t next = pressed ? (prev | mask) : (prev & ~mask);
  while (!buttons_.compare_exchange_weak(prev, next)) {
    next = pressed ? (prev | mask) : (prev & ~mask);
  }
  if (prev == next) return;
  portENTER_CRITICAL(&pendingMux_);
  reportDirty_ = true;
  forceReport_ = true;
  enqueueButtonState(next);
  portEXIT_CRITICAL(&pendingMux_);
  wakeReportTask();
}

void BleMouseService::enqueueButtonState(uint8_t buttons, bool front) {
  if (buttonQueueSize_ >= sizeof(buttonQueue_)) {
    memmove(buttonQueue_, buttonQueue_ + 1, sizeof(buttonQueue_) - 1);
    buttonQueueSize_ = sizeof(buttonQueue_) - 1;
  }
  if (front && buttonQueueSize_ > 0) {
    memmove(buttonQueue_ + 1, buttonQueue_, buttonQueueSize_);
    buttonQueue_[0] = buttons;
  } else {
    buttonQueue_[buttonQueueSize_] = buttons;
  }
  ++buttonQueueSize_;
}

void BleMouseService::updateReportInterval(const NimBLEConnInfo& connection) {
  uint16_t ms = static_cast<uint16_t>(connection.getConnInterval() * 1.25F);
  reportIntervalMs_.store(constrain(ms, 8, 25));
}

void BleMouseService::wakeReportTask() {
  if (reportTask_ != nullptr) xTaskNotifyGive(reportTask_);
}

void BleMouseService::reportTaskEntry(void* context) {
  static_cast<BleMouseService*>(context)->reportTaskLoop();
}

void BleMouseService::reportTaskLoop() {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(15));
    if (!ready_.load()) continue;
    int8_t dx = 0, dy = 0, wheel = 0;
    uint8_t buttons = 0;
    bool hasButton = false, force = false;
    if (!takePending(dx, dy, wheel, buttons, hasButton, force)) continue;
    if (!sendReport(buttons, dx, dy, wheel)) {
      restorePending(dx, dy, wheel, buttons, hasButton, force);
    }
  }
}

bool BleMouseService::takePending(int8_t& dx, int8_t& dy, int8_t& wheel, uint8_t& buttons,
                                  bool& hasButton, bool& force) {
  portENTER_CRITICAL(&pendingMux_);
  if (!reportDirty_ && buttonQueueSize_ == 0 && !forceReport_) {
    portEXIT_CRITICAL(&pendingMux_);
    return false;
  }
  dx = reportDelta(pendingX_);
  dy = reportDelta(pendingY_);
  wheel = reportDelta(pendingWheel_);
  pendingX_ -= dx;
  pendingY_ -= dy;
  pendingWheel_ -= wheel;

  if (buttonQueueSize_ > 0) {
    buttons = buttonQueue_[0];
    memmove(buttonQueue_, buttonQueue_ + 1, buttonQueueSize_ - 1);
    --buttonQueueSize_;
    hasButton = true;
  } else {
    buttons = buttons_.load();
    hasButton = false;
  }
  force = forceReport_;
  forceReport_ = false;
  reportDirty_ = (pendingX_ != 0 || pendingY_ != 0 || pendingWheel_ != 0 || buttonQueueSize_ > 0);
  portEXIT_CRITICAL(&pendingMux_);
  return true;
}

void BleMouseService::restorePending(int8_t dx, int8_t dy, int8_t wheel, uint8_t buttons,
                                     bool hasButton, bool force) {
  portENTER_CRITICAL(&pendingMux_);
  pendingX_ = saturatedAdd(pendingX_, dx);
  pendingY_ = saturatedAdd(pendingY_, dy);
  pendingWheel_ = saturatedAdd(pendingWheel_, wheel);
  if (hasButton) enqueueButtonState(buttons, true);
  if (force) forceReport_ = true;
  reportDirty_ = true;
  portEXIT_CRITICAL(&pendingMux_);
}

bool BleMouseService::sendReport(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel) {
  if (inputReport_ == nullptr) return false;
  MouseReport report{buttons, dx, dy, wheel};
  inputReport_->setValue(reinterpret_cast<uint8_t*>(&report), sizeof(report));
  return inputReport_->notify();
}

}  // namespace ble
