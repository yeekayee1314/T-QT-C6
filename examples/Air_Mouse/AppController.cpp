#include "AppController.h"

#include "BoardConfig.h"

// 跨檔案同步目前模式狀態供螢幕 UI 顯示
bool g_tvMode = false;

namespace app {

namespace {
constexpr uint8_t kBootPin = 9;
constexpr uint8_t kExtSwitchPin = 16;
constexpr uint32_t kScreenTimeoutMs = 10000U;

bool screenAsleep = false;
bool rawBtnLast = false;
bool stableBtnPressed = false;
uint32_t lastDebounceMs = 0;
uint32_t lastBootReleaseMs = 0;
uint32_t lastValidClickMs = 0;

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

  // 1. 讀取實體按鍵並進行 25ms 硬體防彈跳 (Debounce)
  const bool rawPressed = (digitalRead(kBootPin) == LOW) || (digitalRead(kExtSwitchPin) == LOW);
  if (rawPressed != rawBtnLast) {
    lastDebounceMs = nowMs;
    rawBtnLast = rawPressed;
  }

  if ((nowMs - lastDebounceMs) > 25U) {
    if (rawPressed != stableBtnPressed) {
      stableBtnPressed = rawPressed;

      if (stableBtnPressed) {
        // 確認按鍵穩定按下
        lastBootReleaseMs = nowMs;
        if (screenAsleep) {
          setScreenBacklight(true);
        }
        imu_.begin();
        imuOk_ = true;

        // 雙擊判定：兩次有效按下間隔在 60ms ~ 550ms 之間 -> 切換模式
        const uint32_t clickGap = nowMs - lastValidClickMs;
        if (lastValidClickMs != 0 && clickGap >= 60U && clickGap <= 550U) {
          g_tvMode = !g_tvMode;
          mouse_.releaseAll();
          touchButtons_.reset();
          ui_.showControl(imuOk_, touchOk_); // 立即刷新螢幕頂部模式文字
          lastValidClickMs = 0;
        } else {
          lastValidClickMs = nowMs;
        }
      } else {
        // 按鍵穩定放開，開始計算 10 秒休眠倒數
        lastBootReleaseMs = nowMs;
      }
    }
  }

  if (stableBtnPressed) {
    lastBootReleaseMs = nowMs;
  } else if (!screenAsleep && (nowMs - lastBootReleaseMs >= kScreenTimeoutMs)) {
    setScreenBacklight(false);
    mouse_.releaseAll();
    touchButtons_.reset();
  }

  // 2. 觸控螢幕處理（僅在未休眠時生效）
  if (ready && touchOk_ && !screenAsleep) {
    touch_.update(nowMs);
    const auto pt = touch_.point();

    if (!g_tvMode) {
      // === 模式 A：飛鼠模式 (螢幕上下掃動滾輪 + 左右鍵點擊) ===
      if (pt.down && !isTouching) {
        isTouching = true;
        startX = lastX = pt.x;
        startY = lastY = pt.y;
        touchStartMs = nowMs;
        isScrolling = false;
      } else if (pt.down && isTouching) {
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
      } else if (!pt.down && isTouching) {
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
      if (pt.down && !isTouching) {
        isTouching = true;
        startX = lastX = pt.x;
        startY = lastY = pt.y;
        touchStartMs = nowMs;
        gestureTriggered = false;
        activeDirKey = 0;
        ui_.setButtonPressed(input::MouseButton::Left, true);
      } else if (pt.down && isTouching) {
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
      } else if (!pt.down && isTouching) {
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

  motion_.setActive(ready && imuOk_ && !screenAsleep && !g_tvMode);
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
