/*
 * This file is part of the ZombieVerter project.
 *
 * Tests for the MQB Evo / MEB DC/DC frame decoders and builders. The DC/DC
 * frames are real ones from Damien Maguire's VW-MEB-DCDC-Hacking captures.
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
#include "test_list.h"
#include "vag/vag_e2e.h"
#include "vag/vag_frames.h"
#include <string.h>

using namespace std;
using namespace VagFrames;

static void TestBms20Running() {
  /* Built by hand: mode 4, HVIL closed, no welded contactor, pack 353.0 V,
   * link 352.5 V, 10 A charging */
  uint8_t d[8] = {0, 0x20, 0x0C, 0x10, 0x40, 0x91, 0x4A, 0x58};
  Bms20 b;
  ASSERT(DecodeBms20(d, 8, b));
  ASSERT(b.mode == BMS_AC_CHARGING && b.hvil == ST_OK && b.welded == ST_OK);
  ASSERT(b.analogValid && b.packVoltage_dV == 3530 && b.linkVoltage_dV == 3525);
  ASSERT(b.current_dA == 100); // charging is positive
  ASSERT(!b.crash && !b.errShutdown && !b.errShutdownRequest);
}

static void TestBms20FlagsAndInit() {
  /* Damien's script sent this as the pack (mode Init, 360 V): Init carries
   * no valid voltages */
  const uint8_t init[8] = {0xD3, 0x00, 0x07, 0x00, 0x00, 0xD0, 0x07, 0x5A};
  Bms20 b;
  ASSERT(VagE2E::Check(0x0CF, init, 8) && DecodeBms20(init, 8, b));
  ASSERT(b.mode == BMS_INIT && !b.analogValid && b.packVoltage_dV == 0);

  uint8_t f[8] = {0, 0x40, 0x70 | 0x10, 0x00, 0x80, 0xD0, 0x07, 0x00};
  ASSERT(DecodeBms20(f, 8, b));
  ASSERT(b.welded == ST_NOK && b.hvil == ST_NOK && b.errShutdown &&
         b.errShutdownRequest && b.crash && !b.faultPerformance);
  ASSERT(!DecodeBms20(f, 7, b));
}

static void TestDcdc04Captured() {
  const uint8_t standby[8] = {0xA6, 0x03, 0, 0, 0x20, 0xF0, 0x1F, 0x64};
  const uint8_t pchRun[8] = {0x77, 0x08, 0, 0, 0x20, 0xF2, 0x1F, 0x64};
  const uint8_t pchDone[8] = {0xFD, 0x0F, 0, 0, 0x44, 0xF2, 0x1F, 0x63};
  const uint8_t buck[8] = {0x8E, 0x03, 0, 0, 0xC0, 0xF4, 0x1F, 0x64};
  const uint8_t init[8] = {0xA1, 0x01, 0, 0, 0x20, 0xFE, 0x1F, 0x64};
  Dcdc04 m;
  ASSERT(DecodeDcdc04(standby, 8, m) && m.mode == DCDC_STANDBY &&
         !m.prechargeDone);
  ASSERT(DecodeDcdc04(pchRun, 8, m) && m.mode == DCDC_PRECHARGE &&
         !m.prechargeDone);
  ASSERT(DecodeDcdc04(pchDone, 8, m) && m.mode == DCDC_PRECHARGE &&
         m.prechargeDone);
  ASSERT(DecodeDcdc04(buck, 8, m) && m.mode == DCDC_BUCK);
  ASSERT(DecodeDcdc04(init, 8, m) && m.mode == DCDC_INIT);
  ASSERT(VagE2E::Check(0x0F7, pchDone, 8) && VagE2E::Check(0x0F7, buck, 8));
}

static void TestDcdc01Captured() {
  /* 50 ms steps of the capture's precharge: 76.75, 237.5 and 350 V */
  const uint8_t a[8] = {0xC1, 0x37, 0x13, 0x00, 0x74, 0x06, 0x00, 0x6D};
  const uint8_t c[8] = {0x19, 0x8A, 0x57, 0x00, 0xF8, 0x07, 0x00, 0x74};
  Dcdc01 m;
  ASSERT(DecodeDcdc01(a, 8, m) && m.hvVoltage_dV == 767); // 76.75 V
  ASSERT(DecodeDcdc01(c, 8, m) && m.hvVoltage_dV == 3500 &&
         m.lvVoltage_dV == 116);
}

static void TestDcdc03Unset() {
  const uint8_t unset[8] = {0x38, 0x01, 0, 0x08, 0, 0x3E, 0, 0xFE};
  const uint8_t warm[8] = {0x38, 0x01, 0, 0x08, 0, 0x3E, 0, 65};
  int16_t t = 99;
  ASSERT(!DecodeDcdc03(unset, 8, t) && t == 99);
  ASSERT(DecodeDcdc03(warm, 8, t) && t == 25);
}

static void TestBmsLimitsAndSoc() {
  /* BMS_21: discharge 120 A / 40 kW, charge 60 A / 20 kW */
  uint32_t disI = 600, chgI = 300, disP = 400, chgP = 200; // raw
  uint8_t d[8] = {0};
  d[1] = (disI & 0x0F) << 4;
  d[2] = (disI >> 4) & 0xFF;
  d[3] = ((disI >> 12) & 0x01) | ((chgI & 0x7F) << 1);
  d[4] = ((chgI >> 7) & 0x3F) | ((disP & 0x03) << 6);
  d[5] = (disP >> 2) & 0xFF;
  d[6] = ((disP >> 10) & 0x07) | ((chgP & 0x1F) << 3);
  d[7] = (chgP >> 5) & 0xFF;
  Bms21 l;
  ASSERT(DecodeBms21(d, 8, l));
  ASSERT(l.disCurrent_dA == 1200 && l.chgCurrent_dA == 600);
  ASSERT(l.disPower_W == 40000 && l.chgPower_W == 20000);

  /* BMS_22: 55.5 % = 1110 raw, 4000 Wh = 800 raw */
  uint8_t s[8] = {0,
                  0,
                  (uint8_t)((1110 & 0x7F) << 1),
                  (uint8_t)(1110 >> 7),
                  0,
                  0,
                  800 & 0xFF,
                  800 >> 8};
  Bms22 c;
  ASSERT(DecodeBms22(s, 8, c) && c.soc_x20 == 1110 && c.energyValid &&
         c.usableEnergy_Wh == 4000);
  s[6] = 0xFE;
  s[7] = 0xFF;
  ASSERT(DecodeBms22(s, 8, c) && !c.energyValid);
}

static void TestBmsCellsAndIso() {
  /* BMS_11: 25 degC max, 20 degC min, 3.912 V max, 3.890 V min */
  uint16_t hi = 3912 - 1000, lo = 3890 - 1000;
  uint8_t d[8] = {0,
                  0,
                  0,
                  130,
                  120,
                  (uint8_t)(hi & 0xFF),
                  (uint8_t)(((hi >> 8) & 0x0F) | ((lo & 0x0F) << 4)),
                  (uint8_t)(lo >> 4)};
  Bms11 c;
  ASSERT(DecodeBms11(d, 8, c));
  ASSERT(c.tMax_dC == 250 && c.tMin_dC == 200);
  ASSERT(c.cellMax_mV == 3912 && c.cellMin_mV == 3890);

  /* BMS_24: 5000 kOhm = 1000 raw */
  uint8_t i[8] = {0, 0, (1000 & 0x7F) << 1, (1000 >> 7) & 0x1F, 0, 0, 0, 0};
  Bms24 r;
  ASSERT(DecodeBms24(i, 8, r) && r.iso_kOhm == 5000);
}

static void TestHvk01() {
  uint8_t d[8];
  Hvk01 h = {BMS_HV_OFF, DCDC_STANDBY, false, false, true, false};
  BuildHvk01(d, h, 3);
  ASSERT(VagE2E::Check(0x503, d, 8) && VagE2E::Counter(d) == 3);
  ASSERT(d[1] == 0x63 && d[3] == 0xC0 && d[5] == 0x00 && d[6] == 0x63);

  /* Precharging: DC/DC mode 1, precharge bit; the capture's 0xC8 */
  h = {BMS_HV_OFF, DCDC_PRECHARGE, true, false, false, false};
  BuildHvk01(d, h, 5);
  ASSERT(d[1] == 0xE5 && d[3] == 0xC8 && d[6] == 0x60);

  /* Running: pack mode 1, DC/DC buck, isolation request; the capture's
   * byte 3 = 0xD1, byte 5 = 0x42, byte 6 bit 2 */
  h = {BMS_HV_ACTIVE, DCDC_BUCK, false, true, false, true};
  BuildHvk01(d, h, 12);
  ASSERT(d[1] == 0x6C && d[3] == 0xD1 && d[5] == 0x42 && d[6] == 0x64);
  ASSERT(VagE2E::Check(0x503, d, 8));
}

static void TestNvem10MatchesCapture() {
  /* Damien's frames: 13.5 V at counter 0, and the 14.4 V setpoint */
  const uint8_t v135[8] = {0x78, 0x00, 0x00, 0x00, 0x40, 0x00, 0xFD, 0x74};
  const uint8_t v144[8] = {0xF1, 0x00, 0x00, 0x00, 0x40, 0x00, 0xFD, 0x98};
  const uint8_t floor5[8] = {0x03, 0x05, 0x00, 0x00, 0x40, 0x00, 0xFD, 0x00};
  uint8_t d[8];
  BuildNvem10(d, 13500, 0);
  ASSERT(memcmp(d, v135, 8) == 0);
  BuildNvem10(d, 14400, 0);
  ASSERT(memcmp(d, v144, 8) == 0);
  BuildNvem10(d, 10600, 5);
  ASSERT(memcmp(d, floor5, 8) == 0);
  ASSERT(NvemSetpointRaw(9000) == 0 && NvemSetpointRaw(20000) == 216);
}

void VagFramesTest::RunTest() {
  TestBms20Running();
  TestBms20FlagsAndInit();
  TestDcdc04Captured();
  TestDcdc01Captured();
  TestDcdc03Unset();
  TestBmsLimitsAndSoc();
  TestBmsCellsAndIso();
  TestHvk01();
  TestNvem10MatchesCapture();
}
