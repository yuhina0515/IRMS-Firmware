#pragma once
// ─────────────────────────────────────────────────────────────
// MPU6050 驅動 + 互補濾波(header-only,供 IRMS_Sensor.ino 使用)
// 職責:I2C 讀寫、量程設定、陀螺儀零點校準、Pitch/Roll 姿態融合。
// 不含任何 BLE / 判定邏輯(依 ROADMAP D1,判定屬 App 端)。
// ─────────────────────────────────────────────────────────────
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

/** 單次取樣:加速度計推得的角度 + 已扣零點偏移的角速度 */
struct ImuSample {
  float ax, ay, az;     // 正規化加速度向量(保留 atan2 前的資訊)
  float accPitch;       // 矢狀面角(deg,atan2(ay, az))
  float accRoll;        // 冠狀面角(deg,atan2(ax, az))
  float gyroPitchRate;  // 矢狀面角速度(deg/s)
  float gyroRollRate;   // 冠狀面角速度(deg/s)
  float gyroYawRate;    // 繞 Z 軸角速度(deg/s,已扣零點;僅原始串流使用)
  float rawAx, rawAy, rawAz;  // 未正規化加速度(g;僅原始串流使用)
};

class Mpu6050 {
public:
  explicit Mpu6050(uint8_t addr) : addr_(addr) {}

  /** 喚醒 + 設定量程(gyro ±1000dps / accel ±8g)。每步檢查 I2C 回應。 */
  bool begin() {
    Wire.beginTransmission(addr_);
    if (Wire.endTransmission(true) != 0) return false;
    if (!writeReg(0x6B, 0x00)) return false;  // PWR_MGMT_1:喚醒
    if (!writeReg(0x1B, 0x10)) return false;  // GYRO_CONFIG:±1000 dps
    if (!writeReg(0x1C, 0x10)) return false;  // ACCEL_CONFIG:±8 g
    if (!writeReg(0x1A, IMU_DLPF_CFG)) return false;  // CONFIG: low pass against vibration
    ready_ = true;
    return true;
  }

  bool isReady() const { return ready_; }

  /**
   * 讀取一筆樣本(14-byte burst)。失敗回 false 且不動 out。
   * 角速度已扣除 calibrate() 求得的零點偏移。
   */
  bool read(ImuSample &out) {
    Wire.beginTransmission(addr_);
    Wire.write(0x3B);  // ACCEL_XOUT_H
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)addr_, 14, true) != 14) return false;

    const int16_t ax = (Wire.read() << 8) | Wire.read();
    const int16_t ay = (Wire.read() << 8) | Wire.read();
    const int16_t az = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read();  // 溫度,略過
    const int16_t gx = (Wire.read() << 8) | Wire.read();
    const int16_t gy = (Wire.read() << 8) | Wire.read();
    const int16_t gz = (Wire.read() << 8) | Wire.read();

    const float norm = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
    if (norm < 1.0f) return false;
    out.ax = ax / norm;
    out.ay = ay / norm;
    out.az = az / norm;
    out.accPitch      = atan2f((float)ay, (float)az) * 180.0f / PI;
    out.accRoll       = atan2f((float)ax, (float)az) * 180.0f / PI;
    // Sensor axes: gyroRollRate is gx, gyroPitchRate is gy (names kept; the G: packet order uses them).
    out.gyroPitchRate = (float)gy / GYRO_LSB_1000 - offPitch_;
    out.gyroRollRate  = (float)gx / GYRO_LSB_1000 - offRoll_;
    out.gyroYawRate   = (float)gz / GYRO_LSB_1000 - offYaw_;
    out.rawAx = ax / ACCEL_LSB_8G;
    out.rawAy = ay / ACCEL_LSB_8G;
    out.rawAz = az / ACCEL_LSB_8G;
    return true;
  }

  /**
   * 靜態零點校準:取樣平均求陀螺儀零漂。
   * 以 float 直接累加,避免整數截斷精度損失。裝置未就緒時直接跳過。
   */
  void calibrate(int samples) {
    if (!ready_) return;
    float sumPitch = 0.0f, sumRoll = 0.0f, sumYaw = 0.0f;
    int valid = 0;
    offPitch_ = offRoll_ = offYaw_ = 0.0f;  // 校準期間讀原始值
    for (int i = 0; i < samples; i++) {
      ImuSample s;
      if (read(s)) {
        sumPitch += s.gyroPitchRate;
        sumRoll  += s.gyroRollRate;
        sumYaw   += s.gyroYawRate;
        valid++;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (valid > 0) {
      offPitch_ = sumPitch / valid;
      offRoll_  = sumRoll / valid;
      offYaw_   = sumYaw / valid;
    }
  }

private:
  bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission(true) == 0;
  }

  uint8_t addr_;
  bool ready_ = false;
  float offPitch_ = 0.0f;
  float offRoll_ = 0.0f;
  float offYaw_ = 0.0f;
};

inline float accelMagnitude(const ImuSample &s) {
  return sqrtf(s.rawAx * s.rawAx + s.rawAy * s.rawAy + s.rawAz * s.rawAz);
}

/**
 * Gravity direction in the sensor frame (the V: field): carried by the gyro, pulled toward the
 * accelerometer only as far as trust() allows. At rest it equals the accelerometer direction.
 */
class GravityFilter {
public:
  void reset(const ImuSample &s) {
    x_ = s.ax; y_ = s.ay; z_ = s.az;
    const float g = accelMagnitude(s);
    rest_ = fabsf(g - 1.0f) < REST_MAX_DEV ? g : 1.0f;
  }

  /** 0..1: how far this sample's accelerometer can be taken as gravity. */
  float trust(const ImuSample &s) const {
    const float off = fabsf(accelMagnitude(s) - rest_);
    const float t = (ACCEL_TRUST_NONE - off) / (ACCEL_TRUST_NONE - ACCEL_TRUST_FULL);
    return t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
  }

  void update(const ImuSample &s, float dt) {
    if (dt < 0.0f) dt = 0.0f;
    if (dt > DT_CLAMP_S) dt = DT_CLAMP_S;
    // A world-fixed vector seen from a body turning at w changes by (v x w) dt.
    const float wx = s.gyroRollRate * DEG_TO_RAD;   // sensor X
    const float wy = s.gyroPitchRate * DEG_TO_RAD;  // sensor Y
    const float wz = s.gyroYawRate * DEG_TO_RAD;    // sensor Z
    float x = x_ + (y_ * wz - z_ * wy) * dt;
    float y = y_ + (z_ * wx - x_ * wz) * dt;
    float z = z_ + (x_ * wy - y_ * wx) * dt;
    const float g = accelMagnitude(s);
    const float rate2 = s.gyroRollRate * s.gyroRollRate + s.gyroPitchRate * s.gyroPitchRate +
                        s.gyroYawRate * s.gyroYawRate;
    if (rate2 < REST_RATE_DPS * REST_RATE_DPS && fabsf(g - 1.0f) < REST_MAX_DEV) {
      rest_ += (g - rest_) * dt / (REST_TAU_S + dt);
    }
    const float k = trust(s) * dt / (GRAVITY_TAU_S + dt);
    x += k * (s.ax - x);
    y += k * (s.ay - y);
    z += k * (s.az - z);
    const float n = sqrtf(x * x + y * y + z * z);
    if (n < 1e-3f) { reset(s); return; }
    x_ = x / n; y_ = y / n; z_ = z / n;
  }

  float x() const { return x_; }
  float y() const { return y_; }
  float z() const { return z_; }

private:
  float x_ = 0.0f, y_ = 0.0f, z_ = 1.0f;
  float rest_ = 1.0f;  // g read while not rotating
};

/** 單一肢段的 Pitch/Roll 互補濾波器 */
class ComplementaryFilter {
public:
  /** 以加速度計靜態角重設濾波狀態(開機與 I2C 復原後呼叫,防跳變) */
  void reset(const ImuSample &s) {
    pitch_ = s.accPitch;
    roll_  = s.accRoll;
  }

  /** 融合一筆樣本。dt 以 DT_CLAMP_S 夾限,任何停頓後都不會產生積分尖峰。 */
  void update(const ImuSample &s, float dt, float accelTrust) {
    if (dt < 0.0f) dt = 0.0f;
    if (dt > DT_CLAMP_S) dt = DT_CLAMP_S;
    const float w = (1.0f - FILTER_ALPHA) * accelTrust;  // no accel pull during an impact
    // accPitch = atan2(ay, az) turns with +gx and accRoll = atan2(ax, az) with -gy (MPU6050 axes,
    // confirmed on the device 2026-11-29; they were wired the other way round before).
    pitch_ = (1.0f - w) * (pitch_ + s.gyroRollRate  * dt) + w * s.accPitch;
    roll_  = (1.0f - w) * (roll_  - s.gyroPitchRate * dt) + w * s.accRoll;
  }

  float pitch() const { return pitch_; }
  float roll() const { return roll_; }

private:
  float pitch_ = 0.0f;
  float roll_ = 0.0f;
};
