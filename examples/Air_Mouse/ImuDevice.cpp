#include "ImuDevice.h"

#include <cmath>

#include "BoardConfig.h"

namespace drivers {

namespace {
constexpr uint8_t kCtrl1XlReg = 0x10;      // 加速度計控制暫存器
constexpr uint8_t kOutXLowXlReg = 0x28;    // 加速度計輸出起始暫存器
constexpr float kGPerLsb = 0.000061F;      // ±2g 量程係數 (0.061 mg/LSB)
}  // namespace

ImuDevice::ImuDevice(TwoWire& wire)
    : I2cRegisterDevice(wire, board::kImuAddress) {}

bool ImuDevice::begin() {
  pinMode(board::kImuControl, OUTPUT);
#if TQT_C6_BATTERY_V12
  digitalWrite(board::kImuControl, HIGH);
#else
  digitalWrite(board::kImuControl, LOW);
#endif
  delay(20);

  uint8_t whoAmI = 0;
  if (!probe() || !readRegister(kWhoAmIReg, whoAmI) ||
      whoAmI != kExpectedWhoAmI) {
    healthy_ = false;
    return false;
  }

  // 開啟 BDU + 自動遞增，同時啟動陀螺儀 (0x40) 與 加速度計 (0x40: 104Hz, ±2g)
  healthy_ = writeRegister(kCtrl3CReg, 0x44) &&
             writeRegister(kCtrl2GReg, 0x40) &&
             writeRegister(kCtrl1XlReg, 0x40);
  delay(100);
  return healthy_;
}

bool ImuDevice::startStreaming() {
  // 關閉 Gyro-only FIFO，改為直接輪詢讀取最新加速度計傾角
  fifoEnabled_ = false;
  return true;
}

bool ImuDevice::calibrate(uint16_t sampleCount) {
  return healthy_;
}

bool ImuDevice::update(uint32_t nowMs) {
  if (!healthy_ || nowMs - lastSampleMs_ < kSampleIntervalMs) {
    return false;
  }
  lastSampleMs_ = nowMs;

  uint8_t data[6]{};
  if (!readRegisters(kOutXLowXlReg, data, sizeof(data))) {
    return false;
  }

  const int16_t ax = static_cast<int16_t>((static_cast<uint16_t>(data[1]) << 8) | data[0]);
  const int16_t ay = static_cast<int16_t>((static_cast<uint16_t>(data[3]) << 8) | data[2]);
  const int16_t az = static_cast<int16_t>((static_cast<uint16_t>(data[5]) << 8) | data[4]);

  // 將重力加速度 (g) 轉換為角度近似值傳給 CursorEngine
  sample_.xDps = static_cast<float>(ax) * kGPerLsb * 90.0F;
  sample_.yDps = static_cast<float>(ay) * kGPerLsb * 90.0F;
  sample_.zDps = static_cast<float>(az) * kGPerLsb * 90.0F;
  return true;
}

const GyroSample& ImuDevice::gyro() const { return sample_; }

bool ImuDevice::healthy() const { return healthy_; }

bool ImuDevice::readRawGyro(int16_t& x, int16_t& y, int16_t& z) {
  return false;
}

}  // namespace drivers
