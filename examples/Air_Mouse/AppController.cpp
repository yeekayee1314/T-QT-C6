#include "AppController.h"

#include "BoardConfig.h"

namespace app {

namespace {
constexpr uint8_t kBootPin = 9;
constexpr uint8_t kExtSwitchPin = 16;
constexpr uint32_t kScreenTimeoutMs = 10000U;

bool screenAsleep = false;
bool prevButtonPressed = false;
uint32_t lastBootReleaseMs = 0;
uint32_t lastBootPressMs = 0;

bool tvMode = false;

bool isTouching = false;
int16_t startX = 0, startY = 0, lastX = 0, lastY = 0;
uint32_t touchStartMs = 0;
uint32_t lastRepeatMs = 0;
bool gestureTriggered = false;
bool isScrolling = false;
uint8_t activeDirKey = 0;

void setScreenBacklight(bool on) {
  pinMode(board::kLcdBacklight, OUTPUT);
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

bool AppController::begin() {
  Serial0.begin(board::kDebugBaud, SERIAL_8N1, board::kDebugUartRx,
               board::kDebugUartTx);
  delay(100);

  if (!Wire.begin(board::kI2cSda, board::kI2cScl, board::kI2cFrequency)) return false;
  if (!power_.begin()) return false;
  imuOk_ = imu_.begin();
  if (!imuOk_) return false;
  if (!display_.begin()) return false;
  if (!lvgl_.begin()) return false;

  ui_.begin();
  ui_.setBattery(power_.batteryPercent(), power_.charging());
  ui_.showCalibrating();
  lvgl_.task(millis());

  if (imuOk_) {
    for (uint8_t attempt = 1; attempt <= 3; ++attempt) {
      if (imu_.calibrate()) break;
      delay(250);
    }
    imuOk_ = true;
    imu_.startStreaming();
  }

  touchOk_ = touch_.begin();
  ui_.showPairing(false);
  lvgl_.task(millis());

  if (!mouse_.begin("TQT-C6 Air Mouse")) return false;
  if (!motion_.begin()) return false;
  if (!power_.startMonitoring()) return false;

  pinMode(kBootPin, INPUT_PULLUP);
  pinMode(kExtSwitchPin, INPUT_PULLUP);
  lastBootReleaseMs = millis();
  setScreenBacklight(true);
  return true;
}

void AppController::loop() {
  const uint32_t nowMs = millis();
  const bool ready = mouse_.ready();

  // 1. BOOT 掣 (GPIO 9) 或 4P 開關 (GPIO 16) 喚醒與雙擊切換模式
  const bool btnPressed = (digitalRead(kBootPin) == LOW) || (digitalRead(kExtSwitchPin) == LOW);
  if (btnPressed) {
    lastBootReleaseMs = nowMs;
    if (!prevButtonPressed) {
      if (screenAsleep) {
        setScreenBacklight(true);
      }
      imu_.begin();
      imuOk_ = true;

      if (nowMs - lastBootPressMs < 380U) {
        tvMode = !tvMode;
        mouse_.releaseAll();
        touchButtons_.reset();
        lastBootPressMs = 0;
      } else {
        lastBootPressMs = nowMs;
      }
    }
  } else {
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

  // 2. 觸控螢幕處理（僅在未休眠時生效）
  if (ready && touchOk_ && !screenAsleep) {
    touch_.update(nowMs);
    const auto pt = touch_.point();

    if (!tvMode) {
      // === 模式 A：飛鼠模式 (方案 A：直接上下掃動螢幕滾輪 + 左右鍵點擊) ===
      if (pt.pressed && !isTouching) {
        isTouching = true;
        startX = lastX = pt.x;
        startY = lastY = pt.y;
        touchStartMs = nowMs;
        isScrolling = false;
      } else if (pt.pressed && isTouching) {
        int16_t stepY = pt.y - lastY;
        lastX = pt.x;
        lastY = pt.y;
        int16_t diffY = lastY - startY;
        int16_t diffX = lastX - startX;

        if (!isScrolling && abs(diffY) > 16 && abs(diffY) > abs(diffX) * 1.4) {
          isScrolling = true;
          mouse_.releaseAll();
          touchButtons_.reset();
          ui_.setButtonPressed(input::MouseButton::Left, false);
          ui_.setButtonPressed(input::MouseButton::Right, false);
        }

        if (isScrolling) {
          if (abs(stepY) >= 4) {
            mouse_.move(0, 0, stepY > 0 ? -2 : 2);
          }
        }
      } else if (!pt.pressed && isTouching) {
        isTouching = false;
        isScrolling = false;
      }

      if (!isScrolling) {
        input::ButtonEvent event{};
        if (touchButtons_.update(pt, nowMs, event)) {
          handleButtonEvent(event, nowMs);
        }
      }
    } else {
      // === 模式 B：小米盒模式 (滑動方向鍵 + 輕點OK + 長按返回) ===
      if (pt.pressed && !isTouching) {
        isTouching = true;
        startX = lastX = pt.x;
        startY = lastY = pt.y;
        touchStartMs = nowMs;
        gestureTriggered = false;
        activeDirKey = 0;
        ui_.setButtonPressed(input::MouseButton::Left, true);
      } else if (pt.pressed && isTouching) {
        lastX = pt.x;
        lastY = pt.y;
        int16_t diffX = lastX - startX;
        int16_t diffY = lastY - startY;

        if (!gestureTriggered && (abs(diffX) > 14 || abs(diffY) > 14)) {
          if (abs(diffX) > abs(diffY)) {
            activeDirKey = (diffX > 0) ? 0x4F : 0x50;
          } else {
            activeDirKey = (diffY > 0) ? 0x51 : 0x52;
          }
          mouse_.sendKey(activeDirKey);
          gestureTriggered = true;
          lastRepeatMs = nowMs + 260;
        }
        else if (gestureTriggered && activeDirKey != 0 && (nowMs - lastRepeatMs > 150)) {
          mouse_.sendKey(activeDirKey);
          lastRepeatMs = nowMs;
        }
        else if (!gestureTriggered && (nowMs - touchStartMs > 450) && abs(diffX) < 12 && abs(diffY) < 12) {
          mouse_.sendKey(0x29);
          gestureTriggered = true;
          ui_.setButtonPressed(input::MouseButton::Right, true);
        }
      } else if (!pt.pressed && isTouching) {
        isTouching = false;
        ui_.setButtonPressed(input::MouseButton::Left, false);
        ui_.setButtonPressed(input::MouseButton::Right, false);
        if (!gestureTriggered && (nowMs - touchStartMs < 300)) {
          mouse_.sendKey(0x28);
        }
      }
    }
  }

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

  motion_.setActive(ready && imuOk_ && !screenAsleep && !tvMode);
  delay(1);
}

void AppController::updateBatteryUi(uint32_t nowMs) {
  if (nowMs - lastBatteryUiMs_ < 1000U) return;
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
    if (pressed) mouse_.pressLeft();
    else mouse_.releaseLeft();
  } else if (event.button == input::MouseButton::Right) {
    if (pressed) mouse_.pressRight();
    else mouse_.releaseRight();
  }
  motion_.freezeUntil(nowMs + 20);
}

}  // namespace app
