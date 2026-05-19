/*
 * Software License Agreement (BSD 3-Clause License)
 *
 * Copyright (c) 2024- JSK Robotics Laboratory, Shun Hasegawa
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 * * Neither the name of the copyright holder nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <math.h>
#include <stdio.h>
#include <Wire.h>
#include <ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Float32.h>
#include <std_msgs/UInt32.h>
#include <sensor_msgs/Imu.h>
#include "Adafruit_VL53L0X.h"  // Search and install Adafruit_VL53L0X on library manager of Arduino IDE
// https://github.com/adafruit/Adafruit_VL53L0X

#define WIRE Wire
// #define WIRE Wire1  // e.g., built-in Qwiic connector of Arduino Nano R4 (https://docs.arduino.cc/tutorials/nano-r4/user-manual/#ic-overview)

// TODO: Use https://github.com/sparkfun/SparkFun_VCNL4040_Arduino_Library
//       Naive usage of that library seems to make starting/stopping sensor slow
class VCNL4040
{
public:
  // Constants
  enum
  {
    // 7-bit unshifted I2C address of VCNL4040
    VCNL4040_ADDR = 0x60,
    PS_CONF1 = 0x03,
    PS_CONF3 = 0x04,
    PS_DATA_L = 0x08,
  };
  /*
  // Sensitivity of touch/release detection, values closer to zero increase sensitivity
  signed int sensitivity_;
  // exponential average weight parameter / cut-off frequency for high-pass filter
  float ea_;
  // low-pass filtered intensity reading
  unsigned int average_value_;
  bool is_average_init_;
  // FA-II value;
  signed int fa2_;
  */

  VCNL4040()
  /*
    : sensitivity_(1000)
    , ea_(0.3)
    , average_value_(0)
    , is_average_init_(false)
    , fa2_(0)
  */
  {
  }

  ~VCNL4040()
  {
  }

  void init()
  {
    //Set the options for PS_CONF3 and PS_MS bytes
    // uint8_t ms = 0b00000000;  // IR LED current to 50mA
    // uint8_t ms = 0b00000001;  // IR LED current to 75mA
    // uint8_t ms = 0b00000010;  // IR LED current to 100mA
    uint8_t ms = 0b00000110;  // IR LED current to 180mA
    // uint8_t ms = 0b00000111;  // IR LED current to 200mA
    writeToCommandRegister(PS_CONF3, 0x00, ms);
  }

  void startSensing()
  {
    //Clear PS_SD to turn on proximity sensing
    //Integrate 8T, Clear PS_SD bit to begin reading
    //Set PS to 16-bit
    writeToCommandRegister(PS_CONF1, 0b00001110, 0b00001000); //Command register, low byte, high byte
  }

  void stopSensing()
  {
    //Set PS_SD to turn off proximity sensing
    //Set PS_SD bit to stop reading
    writeToCommandRegister(PS_CONF1, 0b00000001, 0b00000000); //Command register, low byte, high byte
  }

  //Reads a two byte value from a command register
  unsigned int readFromCommandRegister(byte commandCode)
  {
    WIRE.beginTransmission(VCNL4040_ADDR);
    WIRE.write(commandCode);
    WIRE.endTransmission(false); //Send a restart command. Do not release bus.

    WIRE.requestFrom(VCNL4040_ADDR, 2); //Command codes have two bytes stored in them

    unsigned int data = WIRE.read();
    data |= WIRE.read() << 8;

    return (data);
  }

  //Write a two byte value to a Command Register
  void writeToCommandRegister(byte commandCode, byte lowVal, byte highVal)
  {
    WIRE.beginTransmission(VCNL4040_ADDR);
    WIRE.write(commandCode);
    WIRE.write(lowVal); //Low byte of command
    WIRE.write(highVal); //High byte of command
    WIRE.endTransmission(); //Release bus
  }

  unsigned int getRawProximity()
  {
    return (readFromCommandRegister(PS_DATA_L));
  }

  /*
  void getProximity(force_proximity_ros::Proximity* prox)
  {
    unsigned int raw = getRawProximity();
    prox->proximity = raw;
    if (!is_average_init_)
    {
      average_value_ = raw;
      is_average_init_ = true;
    }
    prox->average = average_value_;
    signed int fa2derivative = (signed int) average_value_ - raw - fa2_;
    prox->fa2derivative = fa2derivative;
    fa2_ = (signed int) average_value_ - raw;
    prox->fa2 = fa2_;
    if (fa2_ < -sensitivity_)
    {
      prox->mode = "T";
    }
    else if (fa2_ > sensitivity_)
    {
      prox->mode = "R";
    }
    else
    {
      prox->mode = "0";
    }
    average_value_ = ea_ * raw + (1 - ea_) * average_value_;
  }
  */
};

#define TOF_PERIOD_MIN 25  // rate: 40
#define TOF_PERIOD_MAX 200  // rate: 5

// QMI8658 IMU (sold as "Tokmas ICM-42688-PC" but silicon-level a QMI8658).
// Optional: if WHO_AM_I doesn't match at boot, the IMU topic is simply
// never advertised so this firmware also works on bare boards.
namespace qmi
{
const uint8_t ADDR             = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x00;
const uint8_t REG_CTRL1        = 0x02;
const uint8_t REG_CTRL2        = 0x03;
const uint8_t REG_CTRL3        = 0x04;
const uint8_t REG_CTRL5        = 0x06;
const uint8_t REG_CTRL7        = 0x08;
const uint8_t REG_RESET        = 0x60;
const uint8_t REG_AX_L         = 0x35;
const uint8_t WHO_AM_I_VALUE   = 0x05;
const float   ACC_LSB_PER_G    = 4096.0f;
const float   GYRO_LSB_PER_DPS = 16.0f;
const float   G_MPS2           = 9.80665f;
const float   DEG2RAD          = 0.017453292519943295f;
}

static bool qmiReadBytes(uint8_t reg, uint8_t* buf, size_t len)
{
  WIRE.beginTransmission(qmi::ADDR);
  WIRE.write(reg);
  if (WIRE.endTransmission(false) != 0) return false;
  if (WIRE.requestFrom((int)qmi::ADDR, (int)len) < (int)len) return false;
  for (size_t i = 0; i < len; ++i) buf[i] = WIRE.read();
  return true;
}

static bool qmiWriteReg(uint8_t reg, uint8_t val)
{
  WIRE.beginTransmission(qmi::ADDR);
  WIRE.write(reg);
  WIRE.write(val);
  return WIRE.endTransmission() == 0;
}

static bool qmiProbeAndInit()
{
  uint8_t who = 0;
  if (!qmiReadBytes(qmi::REG_WHO_AM_I, &who, 1)) return false;
  if (who != qmi::WHO_AM_I_VALUE) return false;
  qmiWriteReg(qmi::REG_RESET, 0xB0); delay(15);
  qmiWriteReg(qmi::REG_CTRL7, 0x00); delay(5);
  qmiWriteReg(qmi::REG_CTRL1, 0x40);
  qmiWriteReg(qmi::REG_CTRL2, 0x23);  // ±8g, 1kHz
  qmiWriteReg(qmi::REG_CTRL3, 0x73);  // ±2048dps, 1kHz
  qmiWriteReg(qmi::REG_CTRL5, 0x00);  // LPF off
  qmiWriteReg(qmi::REG_CTRL7, 0x03);  // aEN | gEN
  delay(200);
  return true;
}

ros::NodeHandle nh;
std_msgs::UInt32 intensity_msg;
std_msgs::Float32 tof_msg;
sensor_msgs::Imu imu_msg;
ros::Publisher intensity_pub("~output/proximity_intensity/raw", &intensity_msg);
ros::Publisher tof_pub("~output/range_tof/raw", &tof_msg);
ros::Publisher imu_pub("~output/imu", &imu_msg);
bool imu_present;
char imu_frame_id_buf[64] = "imu_frame";

std_msgs::Empty got_en_msg;
ros::Publisher got_en_pub("~got_enabling_command", &got_en_msg);

bool enable_int_command;
void enableIntCb(const std_msgs::Bool& msg)
{
  enable_int_command = msg.data;
  got_en_pub.publish(&got_en_msg);
}
ros::Subscriber<std_msgs::Bool> enable_int_sub("~enable_intensity", &enableIntCb);
// Native srv server of rosserial_arduino causes "Lost sync with device, restarting..." when it is called repeatedly,
// so we instead use sub to get request and pub to return response.
// Multi request subs share single response pub to avoid "Lost sync with device, restarting..." by reducing pub number,
// so you should not publish to different request sub before getting response from sub you previously published to

bool enable_tof_command;
bool enable_tof_state;
void enableTofCb(const std_msgs::Bool& msg)
{
  enable_tof_command = msg.data;
  got_en_pub.publish(&got_en_msg);
}
ros::Subscriber<std_msgs::Bool> enable_tof_sub("~enable_tof", &enableTofCb);
// Native srv server of rosserial_arduino causes "Lost sync with device, restarting..." when it is called repeatedly,
// so we instead use sub to get request and pub to return response.
// Multi request subs share single response pub to avoid "Lost sync with device, restarting..." by reducing pub number,
// so you should not publish to different request sub before getting response from sub you previously published to

bool enable_imu_command;
void enableImuCb(const std_msgs::Bool& msg)
{
  enable_imu_command = msg.data;
  got_en_pub.publish(&got_en_msg);
}
ros::Subscriber<std_msgs::Bool> enable_imu_sub("~enable_imu", &enableImuCb);

unsigned long start_tm;
VCNL4040 intensity_sensor;
Adafruit_VL53L0X tof_sensor;
uint16_t tof_period;  // inter-measurement period of ToF in ms

void setup()
{
  // Bring up I2C *before* the rosserial handshake so we can probe the IMU
  // and advertise its publisher in the same handshake. rosserial's host
  // only learns about publishers that exist when `connected()` flips
  // true; later `nh.advertise()` calls produce "Tried to publish before
  // configured" errors and trigger a sync loss.
  WIRE.begin();
  imu_present = qmiProbeAndInit();

  nh.getHardware()->setBaud(115200);
  // cf. https://arduino.stackexchange.com/questions/296/how-high-of-a-baud-rate-can-i-go-without-errors
  //     http://wormfood.net/avrbaudcalc.php
  // I'm not sure why, but 500000/250000 sometimes causes "Mismatched protocol version" error on Arduino Nano Every
  nh.initNode();
  nh.advertise(intensity_pub);
  nh.advertise(tof_pub);
  nh.advertise(got_en_pub);
  if (imu_present)
  {
    nh.advertise(imu_pub);
  }
  enable_int_command = true;
  nh.subscribe(enable_int_sub);
  enable_tof_command = true;
  nh.subscribe(enable_tof_sub);
  enable_imu_command = true;
  nh.subscribe(enable_imu_sub);
  while (!nh.connected())
  {
    nh.spinOnce();
  }

  int rate = -1;
  if (!nh.getParam("~rate", &rate, 1))
  {
    nh.logwarn("Perhaps you do not pass integer to rate");
  }
  if (rate <= 0)
  {
    tof_period = 0;
  }
  else
  {
    tof_period = 1000.0f / (float) rate;
  }
  if (tof_period < TOF_PERIOD_MIN)
  {
    tof_period = TOF_PERIOD_MIN;
  }
  else if (tof_period > TOF_PERIOD_MAX)
  {
    tof_period = TOF_PERIOD_MAX;
  }

  // WIRE.setClock(400000);
  // Increasing I2C bus speed to 400kHz makes communication unstable on Arduino Nano Every

  intensity_sensor.init();
  intensity_sensor.stopSensing();

  if (!tof_sensor.begin(VL53L0X_I2C_ADDR, false, &WIRE))
  {
    nh.logerror("Failed to boot VL53L0X");
    while (1);
  }
  if (!tof_sensor.setMeasurementTimingBudgetMicroSeconds(20000))
  {
    nh.logerror("Failed to set MeasurementTimingBudget in VL53L0X");
    while (1);
  }
  tof_sensor.stopRangeContinuous();
  // Do not startRangeContinuous here to ensure intensity sensing starts just after ToF sensing
  // TODO: Fix stopRangeContinuous to notify error
  // TODO: Try to reset VL53L0X for recovering from momentary I2C error
  enable_tof_state = false;

  if (imu_present)
  {
    // Pull the per-board frame_id straight from rosparam so we can publish
    // sensor_msgs/Imu directly without a Python republisher in between.
    char* imu_frame_id_arr[1] = {imu_frame_id_buf};
    (void)nh.getParam("~imu_frame_id", imu_frame_id_arr, 1);
    imu_msg.header.frame_id = imu_frame_id_buf;
    // REP-145: orientation not provided → covariance[0] = -1.
    imu_msg.orientation_covariance[0] = -1.0;
  }

  start_tm = millis();
}

void loop()
{
  if (enable_tof_state != enable_tof_command)
  {
    enable_tof_state = enable_tof_command;
    if (enable_tof_command)
    {
      if (!tof_sensor.startRangeContinuous(tof_period))
      {
        nh.logerror("Failed to start measurement in VL53L0X");
        enable_tof_state = false;
        // TODO: Try to reset VL53L0X for recovering from momentary I2C error
      }
      // startRangeContinuous starts continuous timed ranging, not single ranging nor continuous ranging.
      // Single ranging takes much time because it calls VL53L0X_StartMeasurement every time.
      // By using continuous timed ranging, we skip that function in each loop.
      // Also, we can do stable intensity sensing in inter-measurement period of VL53L0X.
      // On low-power device, intensity value becomes unstable when VL53L0X measurement is conducted at the same time.
      // Continuous ranging cannot control inter-measurement period, so we selected continuous timed ranging.
    }
    else
    {
      tof_sensor.stopRangeContinuous();
      // TODO: Fix stopRangeContinuous to notify error
      // TODO: Try to reset VL53L0X for recovering from momentary I2C error
    }
  }

  if (enable_tof_state)
  {
    if (!tof_sensor.waitRangeComplete())
    {
      nh.logerror("Failed to wait completion of Range operation of VL53L0X");
      // TODO: Try to reset VL53L0X for recovering from momentary I2C error
    }
    else
    {
      VL53L0X_RangingMeasurementData_t tof_data;
      if (tof_sensor.getRangingMeasurement(&tof_data) != VL53L0X_ERROR_NONE ||
          tof_sensor.clearInterruptMask() != VL53L0X_ERROR_NONE)
      {
        nh.logerror("Failed to get measurement data of VL53L0X");
        // TODO: Try to reset VL53L0X for recovering from momentary I2C error
      }
      else
      {
        uint8_t status = tof_data.RangeStatus;
        if (status > 5)
        {
          char buf[64];
          snprintf(buf, 64, "RangeStatus of VL53L0X was %d, it is strange", status);
          nh.logerror(buf);
          // TODO: Try to reset VL53L0X for recovering from momentary I2C error
        }
        else
        {
          uint16_t range_mm = tof_data.RangeMilliMeter;
          if ((status != 4) && (range_mm != 0) && (range_mm != 8190))
          {
            tof_msg.data = (float)range_mm / 1000.0f;
            // We do not limit this value between tof_min_range and tof_max_range because
            // https://www.ros.org/reps/rep-0117.html#reference-implementation
            // accepts the case where the value is not between these limits
            // and we assume someone wants to know the value even in that case
          }
          else
          {
            // In our experience, measurement is erroneous when:
            // - RangeStatus is 4 (Phase Fail)
            // - RangeMilliMeter is 0 or 8190
            // Out of range detections are included in those cases, but cannot be distinguished.
            // So we publish NaN in all of those cases.
            // cf. https://www.ros.org/reps/rep-0117.html
            tof_msg.data = NAN;
          }
        }
      }
    }
  }
  else
  {
    while (millis() < start_tm + tof_period);  // Emulate sleep in waitRangeComplete
    tof_msg.data = NAN;
  }
  tof_pub.publish(&tof_msg);
  start_tm = millis();

  if (enable_int_command)
  {
    delayMicroseconds(500);
    // Interval between ToF and intensity sensing. Without this, intensity value becomes unstable
    intensity_sensor.startSensing();
    delayMicroseconds(5000);
    // Interval between startSensing and getProximity. Without this, intensity value becomes 0
  }
  intensity_msg.data = intensity_sensor.getRawProximity();
  intensity_sensor.stopSensing();
  intensity_pub.publish(&intensity_msg);

  if (imu_present && enable_imu_command)
  {
    uint8_t raw[12];
    if (qmiReadBytes(qmi::REG_AX_L, raw, 12))
    {
      int16_t ax = (int16_t)((raw[1]  << 8) | raw[0]);
      int16_t ay = (int16_t)((raw[3]  << 8) | raw[2]);
      int16_t az = (int16_t)((raw[5]  << 8) | raw[4]);
      int16_t gx = (int16_t)((raw[7]  << 8) | raw[6]);
      int16_t gy = (int16_t)((raw[9]  << 8) | raw[8]);
      int16_t gz = (int16_t)((raw[11] << 8) | raw[10]);
      imu_msg.header.stamp = nh.now();
      imu_msg.linear_acceleration.x = ax * qmi::G_MPS2 / qmi::ACC_LSB_PER_G;
      imu_msg.linear_acceleration.y = ay * qmi::G_MPS2 / qmi::ACC_LSB_PER_G;
      imu_msg.linear_acceleration.z = az * qmi::G_MPS2 / qmi::ACC_LSB_PER_G;
      imu_msg.angular_velocity.x    = gx * qmi::DEG2RAD / qmi::GYRO_LSB_PER_DPS;
      imu_msg.angular_velocity.y    = gy * qmi::DEG2RAD / qmi::GYRO_LSB_PER_DPS;
      imu_msg.angular_velocity.z    = gz * qmi::DEG2RAD / qmi::GYRO_LSB_PER_DPS;
      imu_pub.publish(&imu_msg);
    }
  }

  nh.spinOnce();
}
