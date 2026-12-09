/*
 * This file is part of the ZombieVerter project.
 *
 * The VW MQB Evo pack and the MEB DC/DC as one high-voltage system on their
 * own CAN-FD bus: received frames, the HV coordinator and the vehicle frame
 * schedule. The BMS (MqbEvoBms) and DC/DC (MebDCDC) classes are thin
 * adapters that read this and publish parameters.
 *
 * Received frames come in through Receive(). Call it from the same context
 * as Task10Ms() (poll the CAN-FD controller there), not from an interrupt.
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
#ifndef VAG_MQBEVO_H
#define VAG_MQBEVO_H

#include "vag/vag_frames.h"
#include "vag/vag_hvcoord.h"
#include "vag/vag_vehiclesim.h"
#include <stdint.h>

class VagMqbEvo {
public:
  struct Config {
    uint8_t packMode;       // BMS_HV_ACTIVE or BMS_AC_CHARGING
    bool dcdc;              // MEB DC/DC on the bus
    uint16_t lvSetpoint_mV; // DC/DC 12 V setpoint
    uint16_t prechargeTicks;
    bool isoEnable;
  };

  /* Freshness limits, in 10 ms ticks */
  static const uint16_t FAST_TIMEOUT = 10;   // BMS_20, DCDC_04: 10 periods
  static const uint16_t DCDC01_TIMEOUT = 20; // DCDC_01: 4 periods
  static const uint16_t SLOW_TIMEOUT = 200;  // everything else: 2 s

  VagMqbEvo();
  void SetPort(VagSim::Port *p) { port = p; }
  VagSim::Port &Port() { return *port; }

  void Receive(uint32_t id, const uint8_t *data, uint8_t len);
  void Task10Ms(bool hvRequest, const Config &cfg);

  const VagHv::Coordinator &Coordinator() const { return coord; }
  bool HvActive() const { return coord.HvActive(); }
  bool HvFailed() const { return coord.Failed(); }
  bool Busy() const { return coord.Busy(); }

  bool BmsFresh() const { return Age(rxBms20) <= FAST_TIMEOUT; }
  bool DcdcFresh() const { return Age(rxDcdc04) <= FAST_TIMEOUT; }
  bool DcdcHvFresh() const { return Age(rxDcdc01) <= DCDC01_TIMEOUT; }
  bool Fresh(uint32_t rxTick) const { return Age(rxTick) <= SLOW_TIMEOUT; }

  /* Last decoded values, with the tick they arrived */
  VagFrames::Bms20 bms20;
  VagFrames::Bms04 bms04;
  VagFrames::Bms11 bms11;
  VagFrames::Bms21 bms21;
  VagFrames::Bms22 bms22;
  VagFrames::Bms24 bms24;
  VagFrames::Bms25 bms25;
  VagFrames::Dcdc01 dcdc01;
  VagFrames::Dcdc04 dcdc04;
  int16_t dcdcTemp_C;

  uint32_t rxBms20, rxBms04, rxBms11, rxBms21, rxBms22, rxBms24, rxBms25;
  uint32_t rxDcdc01, rxDcdc03, rxDcdc04;

  uint32_t crcErrors; // frames dropped for a bad CRC or a frozen counter
  uint32_t Dropped() const { return sim.Dropped(); }

private:
  uint32_t Age(uint32_t rxTick) const {
    return rxTick == NEVER ? 0xFFFFFFFF : now - rxTick;
  }
  bool Accept(uint32_t id, const uint8_t *data, uint8_t len, uint8_t &last);

  static const uint32_t NEVER = 0xFFFFFFFF;

  VagSim::Port *port;
  VagHv::Coordinator coord;
  VagSim::VehicleSim sim;
  uint32_t now;
  uint16_t bmsUptime;
  uint8_t lastCtrBms20;
  uint8_t lastCtrDcdc04;
};

/* The one instance: the CAN-FD driver feeds it, the adapters read it */
extern VagMqbEvo vagMqbEvo;

#endif // VAG_MQBEVO_H
