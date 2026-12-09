/*
 * This file is part of the ZombieVerter project.
 *
 * The cyclic frames the MQB Evo pack and the MEB DC/DC expect from the rest
 * of a VW car. Frame contents and periods are ported from the MQB Evo
 * branch of MebBattery::transmit_can in the Battery-Emulator project
 * (Software/src/battery/MEB-BATTERY.cpp, GPL-3.0), with HVK_01 and NVEM_10
 * from Battery-Emulator PR #3021 and the 0x5BB keep-alive from Damien
 * Maguire's VW-MEB-DCDC-Hacking captures. NMH_DCDC_NV is left out: the real
 * DC/DC is on the bus.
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
#ifndef VAG_VEHICLESIM_H
#define VAG_VEHICLESIM_H

#include "vag/vag_frames.h"
#include <stdint.h>

namespace VagSim {

/* The CAN-FD port the pack and DC/DC are on. This base class drops every
 * frame: it stands in until the CAN4 (MCP251863) driver exists. */
class Port {
public:
  virtual bool Send(uint32_t id, bool ext, bool fd, const uint8_t *data,
                    uint8_t len) {
    (void)id;
    (void)ext;
    (void)fd;
    (void)data;
    (void)len;
    return false;
  }
  virtual bool Online() { return false; }
};

struct Inputs {
  uint16_t packVoltage_dV; // shown to the pack in EM1_01
  bool kl15;               // Klemmen_Status_01 and NMH_Gateway
  bool dcdc;               // the MEB DC/DC is on the bus: NVEM_10 and 0x5BB
  bool dcdcBuck;           // send the 12 V setpoint, else the 10.6 V floor
  uint16_t lvSetpoint_mV;
  VagFrames::Hvk01 hvk; // from the coordinator
};

const uint8_t MAX_FRAME_LEN = 32;

class VehicleSim {
public:
  VehicleSim();
  /* Call every 10 ms. Sends the frames that are due in this slot. */
  void Tick(Port &port, const Inputs &in);
  /* Frames the port refused since start-up */
  uint32_t Dropped() const { return dropped; }

  /* For tests: build the next copy of frame i without sending it */
  static uint8_t FrameCount();
  static uint32_t FrameId(uint8_t i);
  static uint8_t FramePeriod(uint8_t i); // in 10 ms ticks
  static uint8_t FramePhase(uint8_t i);
  uint8_t Build(uint8_t i, const Inputs &in, uint8_t *out);

private:
  uint8_t slot; // 0..99, ten 10 ms slots per 100 ms, 100 per second
  uint8_t counters[32];
  uint8_t airbagByte7;
  bool airbagToggle;
  uint8_t seconds;
  uint32_t dropped;
};

} // namespace VagSim

#endif // VAG_VEHICLESIM_H
