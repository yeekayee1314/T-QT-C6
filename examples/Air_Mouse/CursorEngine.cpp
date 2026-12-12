#include "CursorEngine.h"

#include <Arduino.h>
#include <cmath>

namespace input {

namespace {
constexpr uint8_t kBootPin = 0;       // 機身實體 BOOT 鍵 (GPIO 0)
constexpr uint8_t kExtSwitchPin = 16; // 4P 擴展座外接開關 (GPIO 16)
bool pinInitialized = false;
bool wasPressed = false;
float centerX = 0.0F;
float centerY = 0.0F;
}  // namespace

bool CursorEngine::update(const drivers::GyroSample& tilt, uint32_t nowMs,
                          int8_t& dx, int8_t& dy) {
  if (!pinInitialized) {
    pinMode(kBootPin, INPUT_PULLUP);
    pinMode(kExtSwitchPin, INPUT_PULLUP);
    pinInitialized = true;
  }

  // 保留你剛才試機已經完全對正嘅 XY 軸方向
  const float rawX = tilt.xDps;
  const float rawY = -tilt.yDps;

  // 檢查係咪按住 BOOT 掣 (GPIO 0) 或者 4P 外接微動開關 (GPIO 16)
  const bool isPressed = (digitalRead(kBootPin) == LOW) || (digitalRead(kExtSwitchPin) == LOW);

  // 未按住按鍵：游標完全鎖定唔會郁
  if (!isPressed) {
    wasPressed = false;
    filteredX_ = 0.0F;
    filteredY_ = 0.0F;
    residualX_ = 0.0F;
    residualY_ = 0.0F;
    lastUpdateMs_ = nowMs;
    xActive_ = false;
    yActive_ = false;
    dx = 0;
    dy = 0;
    return false;
  }

  // 剛按下按鍵嘅第一瞬間：自動將當下握持角度設為搖桿中心點 (0, 0)！
  if (!wasPressed) {
    wasPressed = true;
    centerX = rawX;
    centerY = rawY;
    lastUpdateMs_ = nowMs;
    dx = 0;
    dy = 0;
    return false;
  }

  if (lastUpdateMs_ == 0) {
    lastUpdateMs_ = nowMs;
    dx = 0;
    dy = 0;
    return false;
  }

  const uint32_t elapsedMs = nowMs - lastUpdateMs_;
  lastUpdateMs_ = nowMs;
  const float deltaSeconds = min(elapsedMs * 0.001F, kMaxDeltaSeconds);

  const float offsetX = rawX - centerX;
  const float offsetY = rawY - centerY;

  const float alpha = 1.0F - expf(-deltaSeconds / 0.025F);
  filteredX_ += alpha * (offsetX - filteredX_);
  filteredY_ += alpha * (offsetY - filteredY_);

  residualX_ += response(filteredX_, xActive_) * deltaSeconds;
  residualY_ += response(filteredY_, yActive_) * deltaSeconds;

  const int x = constrain(static_cast<int>(lroundf(residualX_)), -127, 127);
  const int y = constrain(static_cast<int>(lroundf(residualY_)), -127, 127);
  residualX_ -= x;
  residualY_ -= y;

  dx = static_cast<int8_t>(x);
  dy = static_cast<int8_t>(y);
  return dx != 0 || dy != 0;
}

void CursorEngine::reset() {
  filteredX_ = 0.0F;
  filteredY_ = 0.0F;
  residualX_ = 0.0F;
  residualY_ = 0.0F;
  lastUpdateMs_ = 0;
  xActive_ = false;
  yActive_ = false;
  wasPressed = false;
}

float CursorEngine::response(float deg, bool& axisActive) {
  constexpr float kEnterDeadZone = 5.0F;
  constexpr float kExitDeadZone = 3.0F;

  const float magnitude = fabsf(deg);
  if (axisActive) {
    if (magnitude <= kExitDeadZone) {
      axisActive = false;
      return 0.0F;
    }
  } else if (magnitude < kEnterDeadZone) {
    return 0.0F;
  } else {
    axisActive = true;
  }

  const float active = magnitude - kExitDeadZone;
  const float pixels = min(14.0F * active + 0.35F * active * active, 900.0F);
  return copysignf(pixels, deg);
}

}  // namespace input
