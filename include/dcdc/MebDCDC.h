/*
 * This file is part of the ZombieVerter project.
 *
 * VW MEB DC/DC converter (1EA907190G) on the MQB Evo pack's CAN-FD bus.
 * It precharges the HV bus and then bucks to 12 V, both commanded by
 * VagMqbEvo through HVK_01 and NVEM_10. This class only shows its readings;
 * the 12 V setpoint is DCSetPnt. It needs BMS_Mode = VW_MQB_Evo.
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
#ifndef MEBDCDC_H
#define MEBDCDC_H

#include "dcdc/dcdc.h"
#include <stdint.h>

class MebDCDC : public DCDC {
public:
  void SetCanInterface(CanHardware *c) override { can = c; }
  void Task100Ms() override;
};

#endif // MEBDCDC_H
