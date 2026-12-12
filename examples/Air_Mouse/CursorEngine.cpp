#include "CursorEngine.h"

#include <cmath>

namespace input {

namespace {
bool centerSet = false;
int centerSamples = 0;
float sumX = 0.0F;
float sumY = 0.0F;
float centerX = 0.0F;
float centerY = 0.0F;
}  // namespace

bool CursorEngine::update(const drivers::GyroSample& tilt, uint32_t nowMs,
                          int8_t& dx, int8_t& dy) {
  // 對調 X/Y 軸並修正正負號：向右傾->右、向左傾->左、向下傾->下、向上傾->上
    const float rawX = tilt.xDps;
  const float rawY = -tilt.yDps;


  // 每次剛連線時，取樣前 50 筆數據自動設定當下握持角度為「搖桿中心點」
  if (!centerSet) {
    sumX += rawX;
    sumY += rawY;
    centerSamples++;
    if (centerSamples >= 50) {
      centerX = sumX / static_cast<float>(centerSamples);
      centerY = sumY / static_cast<float>(centerSamples);
      centerSet = true;
    }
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

  const float alpha = 1.0F - expf(-deltaSeconds / 0.03F);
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
  centerSet = false;
  centerSamples = 0;
  sumX = 0.0F;
  sumY = 0.0F;
}

float CursorEngine::response(float deg, bool& axisActive) {
  constexpr float kEnterDeadZone = 8.0F;
  constexpr float kExitDeadZone = 5.0F;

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
