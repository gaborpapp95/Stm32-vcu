/*
 * This file is part of the ZombieVerter project.
 *
 * VW MQB Evo hybrid pack (96s, 353 V nominal) on the V1.3 board's CAN-FD
 * port, brought up together with the MEB DC/DC. The work is done by
 * VagMqbEvo (src/vag); this class connects it to the ZombieVerter's
 * parameters and opmode machine.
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
#ifndef MQBEVOBMS_H
#define MQBEVOBMS_H

#include "bms/bms.h"
#include <stdint.h>

class MqbEvoBms : public BMS {
public:
  /* The pack is not on CAN1/CAN2: its frames reach VagMqbEvo directly */
  void SetCanInterface(CanHardware *c) override { can = c; }
  void DeInit() override;
  float MaxChargeCurrent() override;
  void Task10Ms() override;
  void Task100Ms() override;
  bool ReadyForPrecharge() override;
  bool HvActive() override;
  bool HvFailed() override;
};

#endif // MQBEVOBMS_H
