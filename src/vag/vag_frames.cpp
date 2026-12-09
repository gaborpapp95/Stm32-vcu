/*
 * This file is part of the ZombieVerter project.
 *
 * Decoders and builders for the MQB Evo pack and MEB DC/DC frames. Bit
 * layouts ported from Battery-Emulator (MEB-BATTERY.cpp, GPL-3.0) and
 * Battery-Emulator PR #3021.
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
#include "vag/vag_frames.h"
#include "vag/vag_e2e.h"

namespace VagFrames {

bool DecodeBms20(const uint8_t *d, uint8_t len, Bms20 &o) {
  if (len < 8)
    return false;
  o.welded = (d[1] & 0x60) >> 5;
  o.mode = d[2] & 0x07;
  o.hvil = (d[2] & 0x18) >> 3;
  o.errShutdown = (d[2] & 0x20) != 0;
  o.errShutdownRequest = (d[2] & 0x40) != 0;
  o.faultPerformance = (d[2] & 0x80) != 0;
  o.crash = (d[4] & 0x80) != 0;
  /* The pack sends no analog values while it initialises */
  o.analogValid = o.mode != BMS_INIT;
  if (o.analogValid) {
    int32_t rawI = ((int32_t)(d[4] & 0x7F) << 8) | d[3];
    o.current_dA = (int16_t)(rawI - 16300); // charge positive
    int32_t rawLink = ((int32_t)(d[6] & 0x0F) << 8) | d[5];
    o.linkVoltage_dV = (int16_t)((rawLink - 2000) * 5); // 0.5 V, offset 2000
    uint32_t rawPack = ((uint32_t)d[7] << 4) | (d[6] >> 4);
    o.packVoltage_dV = (uint16_t)(rawPack * 5 / 2); // 0.25 V
  } else {
    o.current_dA = 0;
    o.linkVoltage_dV = 0;
    o.packVoltage_dV = 0;
  }
  return true;
}

bool DecodeBms04(const uint8_t *d, uint8_t len, Bms04 &o) {
  if (len < 8)
    return false;
  o.svcDisconnectMissing = (d[1] & 0x20) != 0;
  o.pilotLineOpen = (d[1] & 0x10) != 0;
  o.voltageFree = (d[1] & 0xC0) >> 6;
  o.mil = (d[2] & 0x01) != 0;
  o.errorStatus = (d[2] & 0x70) >> 4;
  o.errorLamp = (d[4] & 0x04) != 0;
  o.warningLamp = (d[4] & 0x08) != 0;
  o.kl30c = (d[4] & 0x30) >> 4;
  return true;
}

bool DecodeBms11(const uint8_t *d, uint8_t len, Bms11 &o) {
  if (len < 8)
    return false;
  o.isoFault = (d[2] & 0xE0) >> 5;
  o.isoStatus = (d[2] & 0x1E) >> 1;
  /* Battery-Emulator parses the rest only while isoFault != 0; the layout
   * does not depend on it, so it is parsed every time here. */
  o.tMax_dC = (int16_t)(d[3] * 5 - 400); // 0.5 degC, offset -40
  o.tMin_dC = (int16_t)(d[4] * 5 - 400);
  o.cellMax_mV = (uint16_t)((((d[6] & 0x0F) << 8) | d[5]) + 1000);
  o.cellMin_mV = (uint16_t)(((d[7] << 4) | (d[6] >> 4)) + 1000);
  return true;
}

bool DecodeBms21(const uint8_t *d, uint8_t len, Bms21 &o) {
  if (len < 8)
    return false;
  uint32_t disP = ((uint32_t)(d[6] & 0x07) << 10) | ((uint32_t)d[5] << 2) |
                  ((d[4] & 0xC0) >> 6);
  uint32_t disI =
      ((uint32_t)(d[3] & 0x01) << 12) | ((uint32_t)d[2] << 4) | (d[1] >> 4);
  uint32_t chgP = ((uint32_t)d[7] << 5) | (d[6] >> 3);
  uint32_t chgI = ((uint32_t)(d[4] & 0x3F) << 7) | (d[3] >> 1);
  o.disPower_W = disP * 100;
  o.chgPower_W = chgP * 100;
  o.disCurrent_dA = (uint16_t)(disI * 2); // 0.2 A
  o.chgCurrent_dA = (uint16_t)(chgI * 2);
  return true;
}

bool DecodeBms22(const uint8_t *d, uint8_t len, Bms22 &o) {
  if (len < 8)
    return false;
  o.soc_x20 = (uint16_t)(((d[3] & 0x0F) << 7) | (d[2] >> 1));
  o.energyValid = !(d[6] == 0xFE && d[7] == 0xFF);
  o.usableEnergy_Wh = o.energyValid ? (((uint32_t)d[7] << 8) | d[6]) * 5 : 0;
  return true;
}

bool DecodeBms24(const uint8_t *d, uint8_t len, Bms24 &o) {
  if (len < 8)
    return false;
  o.iso_kOhm = (uint16_t)((((d[3] & 0x1F) << 7) | (d[2] >> 1)) * 5);
  o.balancing = (d[1] & 0xC0) >> 6;
  return true;
}

bool DecodeBms25(const uint8_t *d, uint8_t len, Bms25 &o) {
  if (len < 8)
    return false;
  o.heaterFitted = (d[1] & 0x20) != 0;
  o.temp_dC = (int16_t)(d[5] * 5 - 400);
  return true;
}

bool DecodeDcdc01(const uint8_t *d, uint8_t len, Dcdc01 &o) {
  if (len < 8)
    return false;
  uint32_t rawHv = ((uint32_t)d[2] << 4) | (d[1] >> 4); // bits 12-23
  o.hvVoltage_dV = (uint16_t)(rawHv * 5 / 2);           // 0.25 V
  int32_t rawI = ((int32_t)(d[4] & 0x03) << 8) | d[3];  // bits 24-33
  o.hvCurrent_dA = (int16_t)(rawI - 511);               // 0.1 A, -51.1 A
  o.lvVoltage_dV = d[7];
  o.lvCurrent_A = (int16_t)((((d[5] & 0x0F) << 6) | (d[4] >> 2)) - 511);
  return true;
}

bool DecodeDcdc03(const uint8_t *d, uint8_t len, int16_t &temp_C) {
  if (len < 8 || d[7] >= 0xFE) // 0xFE/0xFF: no reading yet
    return false;
  temp_C = (int16_t)d[7] - 40;
  return true;
}

bool DecodeDcdc04(const uint8_t *d, uint8_t len, Dcdc04 &o) {
  if (len < 8)
    return false;
  o.mode = (d[5] >> 1) & 0x07;
  o.prechargeDone = ((d[4] >> 2) & 0x01) != 0;
  return true;
}

void BuildHvk01(uint8_t *d, const Hvk01 &r, uint8_t counter) {
  /* Bytes 2, 4 and 7 keep Battery-Emulator's values */
  d[1] = r.precharge ? 0xE0 : 0x60;
  d[2] = 0x00;
  d[3] = 0xC0 | (r.bmsMode & 0x07) | ((r.dcdcMode & 0x07) << 3);
  d[4] = 0x7F;
  d[5] = r.bordnetz ? 0x42 : 0x00;
  d[6] = (r.idle ? 0x63 : 0x60) | (r.isoMeasure ? 0x04 : 0x00);
  d[7] = 0x03;
  VagE2E::Seal(0x503, d, HVK_01_LEN, counter);
}

uint8_t NvemSetpointRaw(uint16_t mV) {
  if (mV < 10600)
    mV = 10600;
  if (mV > 16000)
    mV = 16000;
  return (uint8_t)((mV - 10600) / 25);
}

void BuildNvem10(uint8_t *d, uint16_t setpoint_mV, uint8_t counter) {
  d[1] = 0x00;
  d[2] = 0x00;
  d[3] = 0x00;
  d[4] = 0x40;
  d[5] = 0x00;
  d[6] = 0xFD;
  d[7] = NvemSetpointRaw(setpoint_mV);
  VagE2E::Seal(0x20F, d, NVEM_10_LEN, counter);
}

} // namespace VagFrames
