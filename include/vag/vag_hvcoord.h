/*
 * This file is part of the ZombieVerter project.
 *
 * High-voltage coordinator for the VW MQB Evo pack and the MEB DC/DC.
 * The DC/DC precharges the HV bus from 12 V, the pack closes its own
 * contactors, then the DC/DC bucks to 12 V. One HVK_01 frame commands both.
 *
 * The step order follows Battery-Emulator PR #3021
 * (MebBattery::high_voltage_coordinator, GPL-3.0). Added here: both voltage
 * readings and the precharge-complete flag must agree before the pack
 * closes, a precharge ceiling, a timeout on every step, an ordered shutdown
 * (DC/DC to standby before the pack opens), comms timeouts and the
 * welded-contactor, HVIL, crash and shutdown-request checks.
 *
 * Pure logic: no hardware, no parameters. Ticked every 10 ms.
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
#ifndef VAG_HVCOORD_H
#define VAG_HVCOORD_H

#include "vag/vag_frames.h"
#include <stdint.h>

namespace VagHv {

/* Keep in step with MQBSTATES in param_prj.h */
enum State : uint8_t {
  IDLE = 0,          // HV off, nothing requested
  WAIT_START = 1,    // HV requested, waiting for pack and DC/DC to be ready
  REQ_PRECHARGE = 2, // DC/DC asked to precharge
  PRECHARGING = 3,   // DC/DC precharging, waiting for the voltages to match
  PACK_CLOSE = 4,    // pack asked to close
  REQ_BUCK = 5,      // DC/DC asked to buck to 12 V
  RUNNING = 6,       // HV up, DC/DC in buck
  STOP_DCDC = 7,     // shutdown: DC/DC to standby first
  STOP_PACK = 8,     // shutdown: then the pack opens
  FAULT = 9          // both off in one frame; held until HV request drops
};

/* Keep in step with MQBFAULTS in param_prj.h */
enum Fault : uint16_t {
  F_NONE = 0,
  F_BMS_COMMS = 0x0001,    // BMS_20 missing or frozen
  F_DCDC_COMMS = 0x0002,   // DCDC_04 missing or frozen
  F_BMS_ERROR = 0x0004,    // pack mode Error, or contactors opened unasked
  F_SHUTDOWN_REQ = 0x0008, // pack announced it will open
  F_CRASH = 0x0010,        // pack crash flag
  F_HVIL = 0x0020,         // pack reports HVIL open or faulty
  F_WELDED = 0x0040,       // pack reports a welded contactor
  F_OVERVOLT = 0x0080,     // bus more than 10 V above the pack
  F_TIMEOUT = 0x0100,      // a step did not finish in time
  F_DCDC_ERROR = 0x0200,   // DC/DC reports Error
  F_NO_DCDC = 0x0400,      // no MEB DC/DC configured: nothing to precharge
  F_PACK_DROPPED = 0x0800, // pack left the requested mode
  F_PACK_VOLTAGE = 0x1000  // pack voltage missing or implausible
};

/* Timing, in 10 ms ticks */
const uint16_t BMS_UPTIME_MIN = 100;     // pack alive 1 s before starting
const uint16_t START_TIMEOUT = 500;      // pack and DC/DC ready within 5 s
const uint16_t DCDC_MODE_TIMEOUT = 200;  // DC/DC changes mode within 2 s
const uint16_t PACK_CLOSE_TIMEOUT = 500; // pack closes within 5 s
const uint16_t PACK_OPEN_TIMEOUT = 300;  // pack opens within 3 s
const uint16_t ISO_PERIOD = 1500;        // isolation request 15 s on/off
const uint8_t MATCH_TICKS = 10;          // voltages agree for 100 ms
const uint8_t OVERVOLT_TICKS = 10;       // bus too high for 100 ms

/* Voltage limits, in 0.1 V */
const int16_t MATCH_WINDOW_DV = 100;    // 10 V
const int16_t OVERVOLT_MARGIN_DV = 100; // 10 V
const uint16_t PACK_MIN_DV = 2500;      // pack is 288 V to 403.2 V
const uint16_t PACK_MAX_DV = 4300;

struct Inputs {
  bool hvRequest;          // the ZombieVerter wants HV
  bool dcdcConfigured;     // an MEB DC/DC is on the bus
  uint8_t packMode;        // BMS_HV_ACTIVE or BMS_AC_CHARGING
  uint16_t prechargeTicks; // precharge timeout
  bool isoEnable;          // request isolation measurements while running

  bool bmsFresh;      // BMS_20 received recently with a new counter
  uint16_t bmsUptime; // ticks since BMS_20 started arriving (saturates)
  VagFrames::Bms20 bms;

  bool dcdcFresh; // DCDC_04 received recently with a new counter
  VagFrames::Dcdc04 dcdc;
  bool dcdcHvFresh; // DCDC_01 received recently
  uint16_t dcdcHv_dV;
};

struct Outputs {
  VagFrames::Hvk01 hvk; // what HVK_01 carries next
  State state;
  uint16_t faults;  // faults of the last attempt, kept until the next one
  State failState;  // state in which the last fault happened
  bool dcdcWarning; // DC/DC lost or not bucking while running (HV kept)
};

class Coordinator {
public:
  Coordinator();
  void Tick(const Inputs &in);
  const Outputs &Out() const { return out; }

  bool HvActive() const { return state == RUNNING; }
  bool Failed() const { return state == FAULT; }
  /* Bring-up or shutdown in progress: the ZombieVerter holds its own
   * precharge timeout, as every step here has a timeout of its own */
  bool Busy() const {
    return state != IDLE && state != RUNNING && state != FAULT;
  }

private:
  void Enter(State s);
  void Fail(uint16_t f);
  uint16_t PackFaults(const Inputs &in, int phase) const;
  uint16_t DcdcFaults(const Inputs &in) const;
  bool PackVoltageOk(const Inputs &in) const;
  bool Overvoltage(const Inputs &in);
  bool VoltagesMatch(const Inputs &in) const;
  void SetOutputs(const Inputs &in);

  State state;
  uint16_t stepTicks;
  uint16_t isoTicks;
  uint8_t matchTicks;
  uint8_t overTicks;
  bool isoOn;
  Outputs out;
};

} // namespace VagHv

#endif // VAG_HVCOORD_H
