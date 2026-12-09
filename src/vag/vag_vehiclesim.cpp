/*
 * This file is part of the ZombieVerter project.
 *
 * Cyclic VW vehicle frames for the MQB Evo pack and the MEB DC/DC. Contents
 * ported from Battery-Emulator (MEB-BATTERY.cpp, GPL-3.0) and Battery-
 * Emulator PR #3021; see vag_vehiclesim.h.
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
#include "vag/vag_vehiclesim.h"
#include "vag/vag_e2e.h"
#include <string.h>

using namespace VagFrames;

namespace VagSim {

enum TxFlags : uint8_t {
  TX_EXT = 0x01,     // 29-bit ID
  TX_CLASSIC = 0x02, // classic CAN frame on the FD bus
  TX_E2E = 0x04,     // CRC in byte 0, counter in byte 1
  TX_DCDC = 0x08     // only with the MEB DC/DC on the bus
};

struct TxFrame {
  uint32_t id;
  uint8_t len;
  uint8_t flags;
  uint8_t period; // 10 ms ticks
  uint8_t phase;  // slot within the period, spreads the load
  const uint8_t *data;
};

/* Templates: Battery-Emulator's initial bytes, with the edits it makes on
 * every pass already applied (HVLM_14 byte 5: no DC charge request). */
static const uint8_t ESP_21[] = {0x5F, 0xD0, 0x1F, 0x81, 0, 0, 0, 0};
static const uint8_t AIRBAG_01[] = {0x7E, 0x83, 0x00, 0x01,
                                    0x00, 0x00, 0x15, 0x00};
static const uint8_t EM1_01[] = {
    0x77, 0x0A, 0xFE, 0xE7, 0x7F, 0x10, 0x27, 0x00, 0xE0, 0x7F, 0xFF,
    0xF3, 0x3F, 0xFF, 0xF3, 0x3F, 0xFC, 0x0F, 0x00, 0x00, 0xC0, 0xFF,
    0xFE, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t HVLM_13[] = {
    0x00, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0xFD, 0x83, 0x00, 0x00,
    0x00, 0x00, 0x00, 0xF5, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x07, 0x00};
static const uint8_t HVLM_14[] = {0x00, 0x00, 0x00, 0x00,
                                  0x48, 0x00, 0x00, 0x94};
static const uint8_t KLEMMEN_STATUS_01[] = {0x66, 0x00, 0x00, 0x00};
static const uint8_t MOTOR_14[] = {0x57, 0x0D, 0x00, 0x00,
                                   0x00, 0x02, 0x04, 0x40};
static const uint8_t MOTOR_54[] = {
    0x38, 0x0A, 0xFF, 0x01, 0x01, 0xFF, 0x01, 0x24, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0xFE, 0xFF, 0xFF, 0x00, 0xFF, 0xFF, 0x25,
    0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE};
static const uint8_t ZEROS[] = {0, 0, 0, 0, 0, 0, 0, 0};
static const uint8_t MOTOR_EV_01[] = {0x00, 0x80, 0x12, 0x00,
                                      0x00, 0x00, 0x30, 0x96};
static const uint8_t KLIMA_SENSOR_02[] = {0x7F, 0x2A, 0x00, 0x60,
                                          0xFE, 0x00, 0x00, 0x00};
static const uint8_t MSG_HYB_30[] = {0x00, 0x00, 0x00, 0xFF,
                                     0xEF, 0xFE, 0xFF, 0xFF};
static const uint8_t NMH_KLIMA[] = {0x00, 0x40, 0x08, 0x01, 0, 0, 0, 0};
static const uint8_t NMH_GATEWAY_ON[] = {0x00, 0x50, 0x04, 0x51,
                                         0x19, 0xF7, 0xB0, 0x00};
static const uint8_t NMH_GATEWAY_OFF[] = {0x00, 0x50, 0x04, 0x00,
                                          0x01, 0x02, 0x00, 0x00};
static const uint8_t ETM_01[] = {0xFE, 0xB6, 0x0D, 0x00,
                                 0x00, 0xD5, 0x48, 0xFD};
static const uint8_t HVEM_04[] = {0x00, 0x00, 0x01, 0x3A, 0, 0, 0, 0};
static const uint8_t KLIMA_EV_06[] = {0x00, 0x00, 0x00, 0xA0,
                                      0x02, 0x04, 0x00, 0x30};
static const uint8_t STANDKLIMA_01[] = {0x00, 0xC0, 0x02, 0, 0, 0, 0, 0};
/* Fixed date 2024-08-20 10:05 as in Battery-Emulator; bytes 6 and 7 carry
 * the seconds. Battery-Emulator also copies byte 3 into byte 0. */
static const uint8_t DIAGNOSE_01[] = {0x80, 0xA7, 0x37, 0x80,
                                      0x41, 0xAA, 0x0A, 0x00};
static const uint8_t MOTOR_CODE_01[] = {0x37, 0x18, 0x00, 0x00,
                                        0xF0, 0x00, 0xAA, 0x70};
static const uint8_t REICHWEITE_01[] = {0x23, 0x02, 0x39, 0xC0,
                                        0x1B, 0x8B, 0xC8, 0x1B};
static const uint8_t SYSTEMINFO_01[] = {0xCF, 0x38, 0xAF, 0x5B, 0x25, 0, 0, 0};
static const uint8_t TEMPERATUREN_01[] = {0x00, 0x00, 0x7F, 0, 0, 0, 0, 0};
static const uint8_t KOMBI_02[] = {0xFE, 0xFF, 0xEF, 0xFF,
                                   0x3F, 0x1C, 0x02, 0x94};

enum : uint32_t {
  ID_AIRBAG_01 = 0x040,
  ID_EM1_01 = 0x0C0,
  ID_NVEM_10 = 0x20F,
  ID_KLEMMEN_STATUS_01 = 0x3C0,
  ID_HVK_01 = 0x503,
  ID_DIAGNOSE_01 = 0x6B2,
  ID_NMH_GATEWAY = 0x1B000010
};

/* Phases spread the frames so that no 10 ms slot carries more than three
 * (2.3 on average). Checked by the unit test. */
static const TxFrame frames[] = {
    // 20 ms
    {0x0FD, 8, TX_E2E, 2, 0, ESP_21},
    // 40 ms
    {ID_AIRBAG_01, 8, TX_E2E, 4, 1, AIRBAG_01},
    // 50 ms
    {ID_EM1_01, 32, TX_E2E, 5, 0, EM1_01},
    {ID_NVEM_10, 8, TX_E2E | TX_DCDC, 5, 1, 0},
    // 100 ms
    {ID_HVK_01, 8, TX_E2E, 10, 3, 0},
    {0x271, 32, 0, 10, 7, HVLM_13},
    {0x272, 8, 0, 10, 9, HVLM_14},
    {ID_KLEMMEN_STATUS_01, 4, TX_E2E, 10, 2, KLEMMEN_STATUS_01},
    {0x3BE, 8, TX_E2E, 10, 4, MOTOR_14},
    {0x14C, 32, TX_E2E, 10, 8, MOTOR_54},
    {0x12DD5513, 8, TX_EXT, 10, 1, ZEROS}, // Klima_EV_07
    {0x187, 8, TX_E2E, 10, 3, MOTOR_EV_01},
    // 200 ms
    {0x5E1, 8, 0, 20, 7, KLIMA_SENSOR_02},
    {0x153, 8, 0, 20, 15, MSG_HYB_30}, // CRC not needed
    {0x1B000046, 8, TX_EXT | TX_CLASSIC, 20, 19, NMH_KLIMA},
    {ID_NMH_GATEWAY, 8, TX_EXT | TX_CLASSIC, 20, 0, 0},
    // 500 ms
    {0x16A954B4, 8, TX_EXT, 50, 2, ETM_01},
    {0x569, 8, 0, 50, 4, HVEM_04},
    {0x1A55552B, 8, TX_EXT, 50, 5, KLIMA_EV_06},
    {0x1A555548, 8, TX_EXT, 50, 6, ZEROS}, // ORU_01
    {0x16A954FB, 8, TX_EXT, 50, 7, STANDKLIMA_01},
    {0x5BB, 8, TX_DCDC, 50, 8, ZEROS}, // DC/DC keep-alive
    // 1 s
    {ID_DIAGNOSE_01, 8, 0, 100, 3, DIAGNOSE_01},
    {0x641, 8, TX_E2E, 100, 9, MOTOR_CODE_01},
    {0x5F5, 8, 0, 100, 10, REICHWEITE_01},
    {0x585, 8, 0, 100, 11, SYSTEMINFO_01},
    {0x1A5555A6, 8, TX_EXT, 100, 12, TEMPERATUREN_01},
    {0x6B7, 8, TX_CLASSIC, 100, 14, KOMBI_02}, // MQB only
};

static const uint8_t NUM_FRAMES = sizeof(frames) / sizeof(frames[0]);

VehicleSim::VehicleSim() {
  slot = 0;
  memset(counters, 0, sizeof(counters));
  airbagByte7 = 0;
  airbagToggle = false;
  seconds = 0;
  dropped = 0;
}

uint8_t VehicleSim::FrameCount() { return NUM_FRAMES; }
uint32_t VehicleSim::FrameId(uint8_t i) { return frames[i].id; }
uint8_t VehicleSim::FramePeriod(uint8_t i) { return frames[i].period; }
uint8_t VehicleSim::FramePhase(uint8_t i) { return frames[i].phase; }

uint8_t VehicleSim::Build(uint8_t i, const Inputs &in, uint8_t *d) {
  const TxFrame &f = frames[i];
  uint8_t ctr = counters[i];
  counters[i] = (ctr + 1) & 0x0F;

  switch (f.id) {
  case ID_HVK_01:
    BuildHvk01(d, in.hvk, ctr);
    return HVK_01_LEN;
  case ID_NVEM_10:
    BuildNvem10(d, in.dcdcBuck ? in.lvSetpoint_mV : 10600, ctr);
    return NVEM_10_LEN;
  case ID_NMH_GATEWAY:
    memcpy(d, in.kl15 ? NMH_GATEWAY_ON : NMH_GATEWAY_OFF, 8);
    return 8;
  default:
    memcpy(d, f.data, f.len);
    break;
  }

  switch (f.id) {
  case ID_AIRBAG_01:
    /* Byte 7 counts up on every other frame */
    d[7] = airbagByte7;
    if (airbagToggle)
      airbagByte7++;
    airbagToggle = !airbagToggle;
    break;
  case ID_EM1_01: {
    /* DC voltage at 0.25 V per bit, 12 bits over bytes 7 and 8 */
    uint16_t raw = (uint16_t)((in.packVoltage_dV / 10) * 4);
    d[7] = raw & 0xFF;
    d[8] = (d[8] & 0xF0) | ((raw >> 8) & 0x0F);
    break;
  }
  case ID_KLEMMEN_STATUS_01:
    d[2] = in.kl15 ? 0x02 : 0x00;
    break;
  case ID_DIAGNOSE_01:
    d[6] = (uint8_t)(((seconds & 0x01) << 7) | d[6]);
    d[7] = (uint8_t)((seconds & 0x3E) >> 1);
    seconds = (seconds + 1) % 60;
    break;
  default:
    break;
  }

  if (f.flags & TX_E2E)
    VagE2E::Seal(f.id, d, f.len, ctr);
  return f.len;
}

void VehicleSim::Tick(Port &port, const Inputs &in) {
  uint8_t buf[MAX_FRAME_LEN];

  for (uint8_t i = 0; i < NUM_FRAMES; i++) {
    const TxFrame &f = frames[i];
    if (slot % f.period != f.phase % f.period)
      continue;
    if ((f.flags & TX_DCDC) && !in.dcdc)
      continue;
    uint8_t len = Build(i, in, buf);
    if (!port.Send(f.id, (f.flags & TX_EXT) != 0, (f.flags & TX_CLASSIC) == 0,
                   buf, len))
      dropped++;
  }
  slot = (slot + 1) % 100;
}

} // namespace VagSim
