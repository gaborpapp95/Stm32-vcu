/*
 * This file is part of the ZombieVerter project.
 *
 * VW end-to-end protection (CRC + counter) for the MQB Evo pack and the
 * MEB DC/DC on their CAN-FD bus. The checksum scheme and the per-frame
 * constants are ported from the Battery-Emulator project
 * (Software/src/battery/MEB-BATTERY.cpp, GPL-3.0), with NVEM_10 added from
 * Battery-Emulator PR #3021 and Damien Maguire's VW-MEB-DCDC-Hacking.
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
#ifndef VAG_E2E_H
#define VAG_E2E_H

#include <stdint.h>

/* Frame layout used by every protected VW frame on this bus:
 *   byte 0          CRC-8H2F (AUTOSAR: poly 0x2F, init 0xFF, xor-out 0xFF)
 *   byte 1 bits 0-3 4-bit message counter
 * The CRC runs over bytes 1..len-1 and then over one constant byte that
 * depends on the frame ID and the counter value (the "data ID" table).
 */
namespace VagE2E {

/* CAN IDs (11-bit unless noted) that carry a CRC with a known constant table. */
enum FrameId : uint32_t {
  Airbag_01 = 0x040,
  BMS_HYB_02 = 0x097,
  EM1_01 = 0x0C0,
  BMS_20 = 0x0CF,
  DCDC_04 = 0x0F7,
  ESC_51_Auth = 0x0FC,
  ESP_21 = 0x0FD,
  BMS_HYB_04 = 0x124,
  Motor_54 = 0x14C,
  MSG_HYB_30 = 0x153,
  Motor_EV_01 = 0x187,
  NVEM_10 = 0x20F,
  MSG_HYB_01 = 0x3A6,
  DC_HYB_02 = 0x3AF,
  Motor_14 = 0x3BE,
  Klemmen_Status_01 = 0x3C0,
  HVK_01 = 0x503,
  BMS_DC_01 = 0x578,
  BMS_04 = 0x5A2,
  BMS_07 = 0x5CA,
  Motor_Code_01 = 0x641,
  BMS_HYB_06 = 0x6A3,
  EM_HYB_05 = 0x6A4,
  BMS_11 = 0x16A954A6, /* 29-bit */
};

/* True if the ID has a constant table, i.e. Crc()/Check()/Seal() are valid. */
bool HasProfile(uint32_t id);

/* Plain CRC-8H2F over a buffer, continuing from crc. No final XOR is
 * applied when xorOut is 0. Exposed for tests. */
uint8_t Crc8H2F(const uint8_t *data, uint32_t len, uint8_t crc,
                uint8_t xorOut);

/* CRC for byte 0 of a frame. len is the frame's data length (>= 2).
 * Returns 0 for an unknown ID or a bad length. */
uint8_t Crc(uint32_t id, const uint8_t *data, uint8_t len);

/* True if byte 0 holds the correct CRC for this frame. Always false for
 * an ID without a profile. */
bool Check(uint32_t id, const uint8_t *data, uint8_t len);

/* Write the counter into the low nibble of byte 1 (high nibble kept), then
 * the CRC into byte 0. Does nothing for an ID without a profile. */
void Seal(uint32_t id, uint8_t *data, uint8_t len, uint8_t counter);

/* Counter carried in byte 1. */
inline uint8_t Counter(const uint8_t *data) { return data[1] & 0x0F; }

} // namespace VagE2E

#endif // VAG_E2E_H
