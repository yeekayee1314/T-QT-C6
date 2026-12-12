#include "AppController.h"

#include "BoardConfig.h"

namespace app {

namespace {
constexpr uint8_t kBootPin = 9;              // 機身實體 BOOT 掣 (GPIO 9)
constexpr uint8_t kExtSwitchPin = 16;        // 4P 擴展座外接開關 (GPIO 16)
constexpr uint32_t kScreenTimeoutMs = 10000U; // 放開 BOOT 掣後 10 秒自動休眠

bool screenAsleep = false;
bool prevButtonPressed = false;
uint32_t lastBootReleaseMs = 0;

void setScreenBacklight(bool on) {
  pinMode(board::kLcdBacklight, OUTPUT);
  // 根據 BoardConfig.h：LOW 為亮燈、HIGH 為熄燈
  digitalWrite(board::kLcdBacklight, on ? LOW : HIGH);
  screenAsleep = !on;
}
}  // namespace

AppController::AppController()
    : touch_(Wire),
      imu_(Wire),
      power_(Wire),
      motion_(imu_, cursor_, mouse_),
      lvgl_(display_) {}

//process:i2c->pmu->imu->lvgl->imu_cali->touch
bool AppController::begin() {
  Serial0.begin(board::kDebugBaud, SERIAL_8N1, board::kDebugUartRx,
               board::kDebugUartTx);
  delay(100);
  Serial0.println("T-QT-C6 Air Mouse starting");

  const bool i2cOk = Wire.begin(board::kI2cSda, board::kI2cScl,
                                board::kI2cFrequency);
  if (!i2cOk) {
    return false;
  }

  const bool pmuOk = power_.begin();
  if (!pmuOk) {
    return false;
  }

  imuOk_ = imu_.begin();
  if (!imuOk_) {
    return false;
  }

  if (!display_.begin()) {
    return false;
  }
  if (!lvgl_.begin()) {
    return false;
  }
  ui_.begin();
  ui_.setBattery(power_.batteryPercent(), power_.charging());
  ui_.showCalibrating();
  lvgl_.task(millis());

  if (imuOk_) {
    bool calibrated = false;
    for (uint8_t attempt = 1; attempt <= 3 && !calibrated; ++attempt) {
      calibrated = imu_.calibrate();
      if (!calibrated) {
        delay(250);
      }
    }
    imuOk_ = true; // 強制放行啟用加速度計
    if (imuOk_) {
      imu_.startStreaming();
    }
  }

  touchOk_ = touch_.begin();

  ui_.showPairing(false);
  lvgl_.task(millis());

  if (!mouse_.begin("TQT-C6 Air Mouse")) {
    return false;
  }

  if (!motion_.begin()) {
    return false;
  }

  if (!power_.startMonitoring()) {
    return false;
  }

  pinMode(kBootPin, INPUT_PULLUP);
  pinMode(kExtSwitchPin, INPUT_PULLUP);
  lastBootReleaseMs = millis();
  setScreenBacklight(true);

  return true;
}

void AppController::loop() {
  const uint32_t nowMs = millis();
  const bool ready = mouse_.ready();

  // 1. 嚴格只由 BOOT 掣 (GPIO 9) 或 4P 外接開關 (GPIO 16) 負責喚醒
  const bool btnPressed = (digitalRead(kBootPin) == LOW) || (digitalRead(kExtSwitchPin) == LOW);
  if (btnPressed) {
    lastBootReleaseMs = nowMs; // 按住期間持續重置 10 秒倒數
    if (!prevButtonPressed) {
      // 剛按下 BOOT 掣的一瞬間：喚醒螢幕 ＋ 重新喚醒加速度計
      if (screenAsleep) {
        setScreenBacklight(true);
      }
      imu_.begin();
      imuOk_ = true;
    }
  } else {
    // 放開 BOOT 掣的瞬間，開始計算 10 秒休眠倒數
    if (prevButtonPressed) {
      lastBootReleaseMs = nowMs;
    }
    if (!screenAsleep && (nowMs - lastBootReleaseMs >= kScreenTimeoutMs)) {
      setScreenBacklight(false);
      mouse_.releaseAll();
      touchButtons_.reset();
    }
  }
  prevButtonPressed = btnPressed;

  // 2. 觸控螢幕處理：只有當「螢幕亮起（未休眠）」時才允許點擊左右鍵，休眠期間觸碰完全無效且不會喚醒
  if (ready && touchOk_ && !screenAsleep) {
    touch_.update(nowMs);
    input::ButtonEvent event{};
    if (touchButtons_.update(touch_.point(), nowMs, event)) {
      handleButtonEvent(event, nowMs);
    }
  }

  // 3. 螢幕休眠時降低 LVGL 刷新頻率以最大化省電
  lvgl_.task(nowMs, screenAsleep ? 50 : (ready ? 25 : 5));
  updateBatteryUi(nowMs);

  const bool linkConnected = mouse_.linkConnected();
  handleConnectionState(ready, linkConnected);

  if (linkConnected && !ready) {
    if (notReadySinceMs_ == 0) {
      notReadySinceMs_ = nowMs;
    } else if (!reconnectRequested_ && nowMs - notReadySinceMs_ >= 8000U) {
      reconnectRequested_ = true;
      mouse_.forceReconnect();
    }
  } else {
    notReadySinceMs_ = 0;
    reconnectRequested_ = false;
  }

  // 只有在未休眠且按住 BOOT 掣時，加速度計游標才處於啟動狀態
  motion_.setActive(ready && imuOk_ && !screenAsleep);
  delay(1);
}

void AppController::updateBatteryUi(uint32_t nowMs) {
  if (nowMs - lastBatteryUiMs_ < 1000U) {
    return;
  }
  lastBatteryUiMs_ = nowMs;
  ui_.setBattery(power_.batteryPercent(), power_.charging());
}

void AppController::handleConnectionState(bool ready, bool linkConnected) {
  if (ready != lastReady_) {
    mouse_.releaseAll();
    touchButtons_.reset();
    ui_.setButtonPressed(input::MouseButton::Left, false);
    ui_.setButtonPressed(input::MouseButton::Right, false);

    if (ready) {
      ui_.showControl(imuOk_, touchOk_);
    } else {
      ui_.showPairing(linkConnected);
    }
    lastReady_ = ready;
  } else if (!ready && linkConnected != lastLinkConnected_) {
    ui_.showPairing(linkConnected);
  }
  lastLinkConnected_ = linkConnected;
}

void AppController::handleButtonEvent(const input::ButtonEvent& event,
                                      uint32_t nowMs) {
  const bool pressed = event.type == input::ButtonEventType::Pressed;
  ui_.setButtonPressed(event.button, pressed);

  if (event.button == input::MouseButton::Left) {
    if (pressed) {
      mouse_.pressLeft();
    } else {
      mouse_.releaseLeft();
    }
  } else if (event.button == input::MouseButton::Right) {
    if (pressed) {
      mouse_.pressRight();
    } else {
      mouse_.releaseRight();
    }
  }

  motion_.freezeUntil(nowMs + 20);
}

}  // namespace app
