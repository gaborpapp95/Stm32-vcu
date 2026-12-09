/*
 * This file is part of the ZombieVerter project.
 *
 * Decoders and builders for the frames the ZombieVerter exchanges with the
 * VW MQB Evo hybrid pack and the MEB DC/DC (1EA907190G) on their CAN-FD bus.
 * Bit layouts are ported from the Battery-Emulator project
 * (Software/src/battery/MEB-BATTERY.cpp, GPL-3.0) and Battery-Emulator
 * PR #3021 (DC/DC frames, HVK_01 layout, NVEM_10), checked against Damien
 * Maguire's VW-MEB-DCDC-Hacking captures.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#ifndef VAG_FRAMES_H
#define VAG_FRAMES_H

#include <stdint.h>

namespace VagFrames {

/* Frames sent by the pack and the DC/DC */
enum RxId : uint32_t {
  ID_BMS_20 = 0x0CF,      // 10 ms: mode, voltages, current, HVIL, faults
  ID_DCDC_04 = 0x0F7,     // 10 ms: DC/DC mode, precharge complete
  ID_DCDC_01 = 0x2AE,     // 50 ms: HV and 12 V side voltage and current
  ID_DCDC_02 = 0x3F4,     // 50 ms: load
  ID_BMS_04 = 0x5A2,      // pilot line, KL30C, error status
  ID_DCDC_03 = 0x5CD,     // 500 ms: temperature
  ID_BMS_21 = 0x12DD54D0, // charge and discharge limits
  ID_BMS_22 = 0x12DD54D1, // SoC, usable energy
  ID_BMS_11 = 0x16A954A6, // cell voltages, temperatures, isolation status
  ID_BMS_24 = 0x1A555550, // isolation resistance, balancing
  ID_BMS_25 = 0x1A555551  // heater fitted, battery temperature
};

/* Pack modes, as requested in HVK_01 and reported in BMS_20 */
enum BmsMode : uint8_t {
  BMS_HV_OFF = 0,
  BMS_HV_ACTIVE = 1,
  BMS_BALANCING = 2,
  BMS_EXT_CHARGING = 3,
  BMS_AC_CHARGING = 4,
  BMS_ERROR = 5,
  BMS_DC_CHARGING = 6,
  BMS_INIT = 7
};

/* DC/DC modes, as requested in HVK_01 and reported in DCDC_04 */
enum DcdcMode : uint8_t {
  DCDC_STANDBY = 0,
  DCDC_PRECHARGE = 1,
  DCDC_BUCK = 2,
  DCDC_ERROR = 5,
  DCDC_INIT = 7
};

/* Two-bit status fields: 0 init, 1 OK, 2 not OK, 3 fault */
enum Status2 : uint8_t { ST_INIT = 0, ST_OK = 1, ST_NOK = 2, ST_FAULT = 3 };

struct Bms20 {
  uint8_t mode;            // BmsMode
  uint8_t welded;          // 0 no result, 1 none welded, 2 welded, 3 fault
  uint8_t hvil;            // 0 init, 1 closed, 2 open, 3 fault
  bool errShutdown;        // contactors opened without notice
  bool errShutdownRequest; // contactors about to open
  bool faultPerformance;   // pack performance limited
  bool crash;              // crash detected, contactors open
  bool analogValid;        // false in mode INIT: no voltages or current
  int16_t current_dA;      // positive = charging, as Battery-Emulator and
                           // the ZombieVerter's charge termination use
  int16_t linkVoltage_dV;  // outside the contactors (intermediate circuit)
  uint16_t packVoltage_dV; // at the cells, inside the contactors
};

struct Bms04 {
  bool svcDisconnectMissing;
  bool pilotLineOpen;
  uint8_t voltageFree; // 0 init, 1 link < 20 V, 2 link >= 25 V, 3 fault
  bool mil;
  uint8_t errorStatus; // 0 OK .. 6 no function, 7 init
  bool errorLamp;
  bool warningLamp;
  uint8_t kl30c; // Status2
};

struct Bms11 {
  uint8_t isoFault;
  uint8_t isoStatus;
  int16_t tMax_dC; // 0.1 degC
  int16_t tMin_dC;
  uint16_t cellMax_mV;
  uint16_t cellMin_mV;
};

struct Bms21 {
  uint32_t disPower_W;
  uint32_t chgPower_W;
  uint16_t disCurrent_dA;
  uint16_t chgCurrent_dA;
};

struct Bms22 {
  uint16_t soc_x20; // 0.05 % per bit
  bool energyValid; // usableEnergy_Wh is set
  uint32_t usableEnergy_Wh;
};

struct Bms24 {
  uint16_t iso_kOhm;
  uint8_t balancing;
};

struct Bms25 {
  bool heaterFitted;
  int16_t temp_dC;
};

struct Dcdc01 {
  uint16_t hvVoltage_dV;
  int16_t hvCurrent_dA;
  uint8_t lvVoltage_dV;
  int16_t lvCurrent_A;
};

struct Dcdc04 {
  uint8_t mode; // DcdcMode
  bool prechargeDone;
};

/* Every decoder returns false if the frame is too short. CRC and counter
 * checks are done by the caller with VagE2E. */
bool DecodeBms20(const uint8_t *d, uint8_t len, Bms20 &out);
bool DecodeBms04(const uint8_t *d, uint8_t len, Bms04 &out);
bool DecodeBms11(const uint8_t *d, uint8_t len, Bms11 &out);
bool DecodeBms21(const uint8_t *d, uint8_t len, Bms21 &out);
bool DecodeBms22(const uint8_t *d, uint8_t len, Bms22 &out);
bool DecodeBms24(const uint8_t *d, uint8_t len, Bms24 &out);
bool DecodeBms25(const uint8_t *d, uint8_t len, Bms25 &out);
bool DecodeDcdc01(const uint8_t *d, uint8_t len, Dcdc01 &out);
bool DecodeDcdc03(const uint8_t *d, uint8_t len, int16_t &temp_C);
bool DecodeDcdc04(const uint8_t *d, uint8_t len, Dcdc04 &out);

/* HVK_01 (0x503, 8 bytes, 100 ms): one frame commands both the pack and the
 * DC/DC. Layout from Battery-Emulator PR #3021, which matches the frames in
 * Damien Maguire's DC/DC captures except for the fixed bytes:
 *                    byte 1 hi  byte 4  byte 5 on  byte 6 on/off  byte 7
 *   PR #3021 (here)  0x60       0x7F    0x42       0x60/0x63      0x03
 *   Damien's DC/DC   0x60       0x0F    0x42       0xE0/0xE3      0x00
 *   BE main (pack)   0x30/0x10  0x7F    0x82       0xE0/0xE3      0x03
 * BE main also leaves the DC/DC bits (byte 3 bits 3-5) at 0. Which of these
 * the pack needs is checked in the bench reference run (work package 0). */
struct Hvk01 {
  uint8_t bmsMode;  // BmsMode, bits 0-2 of byte 3
  uint8_t dcdcMode; // DcdcMode, bits 3-5 of byte 3
  bool precharge;   // HVK_Vorladung_aktiv, byte 1 bit 7
  bool bordnetz;    // HV_Bordnetz_aktiv, byte 5
  bool idle;        // byte 6 = 0x63 when idle, 0x60 otherwise
  bool isoMeasure;  // isolation measurement request, byte 6 bit 2
};
const uint8_t HVK_01_LEN = 8;
void BuildHvk01(uint8_t *d, const Hvk01 &req, uint8_t counter);

/* NVEM_10 (0x20F, 8 bytes, 50 ms): DC/DC 12 V setpoint,
 * 10.6 V + raw * 25 mV, 10.6 V to 16.0 V. */
const uint8_t NVEM_10_LEN = 8;
uint8_t NvemSetpointRaw(uint16_t setpoint_mV);
void BuildNvem10(uint8_t *d, uint16_t setpoint_mV, uint8_t counter);

} // namespace VagFrames

#endif // VAG_FRAMES_H
