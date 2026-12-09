/*
 * This file is part of the ZombieVerter project.
 *
 * Unit tests for the VW CRC + counter module. The frames below are copied
 * from Damien Maguire's VW-MEB-DCDC-Hacking captures (the CSV files in
 * CAN_Logs, GPL-3.0). The DCDC_04 frames were sent by a real Bosch Gen4H13
 * DC/DC (1EA907190G).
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
#include <string.h>

using namespace std;

struct Vector {
  uint32_t id;
  uint8_t data[8];
};

static const Vector captured[] = {
    // BMS_20, sent by the precharge script (working_precharge.csv)
    {0x0CF, {0xD3, 0x00, 0x07, 0x00, 0x00, 0xD0, 0x07, 0x5A}},
    {0x0CF, {0x97, 0x01, 0x07, 0x00, 0x00, 0xD0, 0x07, 0x5A}},
    // DCDC_04, sent by the DC/DC itself (dcdc_running_13_15.csv)
    {0x0F7, {0x29, 0x01, 0x00, 0x00, 0x40, 0xFE, 0x1F, 0x64}},
    {0x0F7, {0x4F, 0x02, 0x00, 0x00, 0x40, 0xFE, 0x1F, 0x64}},
    {0x0F7, {0xDA, 0x03, 0x00, 0x00, 0x40, 0xFE, 0x1F, 0x64}},
    // NVEM_10 (dcdc_13_15_framestorun.csv)
    {0x20F, {0x03, 0x05, 0x00, 0x00, 0x40, 0x00, 0xFD, 0x00}},
    {0x20F, {0xFD, 0x06, 0x00, 0x00, 0x40, 0x00, 0xFD, 0x00}},
    // HVK_01 (dcdc_13_15_framestorun.csv)
    {0x503, {0x49, 0x61, 0x00, 0xFF, 0x7F, 0x80, 0xE3, 0x00}},
    {0x503, {0x03, 0x62, 0x00, 0xFF, 0x7F, 0x80, 0xE3, 0x00}},
    {0x503, {0x2C, 0x63, 0x00, 0xFF, 0x7F, 0x80, 0xE3, 0x00}},
};

static void TestCapturedFramesPass() {
  int bad = 0;
  for (unsigned i = 0; i < sizeof(captured) / sizeof(captured[0]); i++) {
    if (!VagE2E::Check(captured[i].id, captured[i].data, 8))
      bad++;
  }
  ASSERT(bad == 0);
}

static void TestCorruptedFrameFails() {
  uint8_t d[8];
  memcpy(d, captured[2].data, 8);
  d[5] ^= 0x01; // flip one payload bit
  ASSERT(!VagE2E::Check(0x0F7, d, 8));
}

static void TestSealReproducesCapture() {
  // Rebuild HVK_01 counter 2 from its payload: Seal must give the captured CRC
  uint8_t d[8] = {0x00, 0x60, 0x00, 0xFF, 0x7F, 0x80, 0xE3, 0x00};
  VagE2E::Seal(0x503, d, 8, 2);
  ASSERT(d[1] == 0x62 && d[0] == 0x03);
}

static void TestSealKeepsHighNibble() {
  uint8_t d[8] = {0x00, 0xE0, 0x00, 0xC8, 0x0F, 0x00, 0x60, 0x00};
  VagE2E::Seal(0x503, d, 8, 0x1F); // only the low nibble of the counter
  ASSERT(d[1] == 0xEF && VagE2E::Check(0x503, d, 8));
}

static void TestUnknownIdNeverPasses() {
  uint8_t d[8] = {0};
  ASSERT(!VagE2E::HasProfile(0x2AE) && !VagE2E::Check(0x2AE, d, 8));
}

static void TestLongFrame() {
  // 32-byte frames (HVLM_13, EM1_01, Motor_54) use the same scheme
  uint8_t d[32];
  for (int i = 0; i < 32; i++)
    d[i] = (uint8_t)(i * 7);
  VagE2E::Seal(0x0C0, d, 32, 9);
  ASSERT(VagE2E::Check(0x0C0, d, 32) && VagE2E::Counter(d) == 9);
}

void VagE2ETest::RunTest() {
  TestCapturedFramesPass();
  TestCorruptedFrameFails();
  TestSealReproducesCapture();
  TestSealKeepsHighNibble();
  TestUnknownIdNeverPasses();
  TestLongFrame();
}
