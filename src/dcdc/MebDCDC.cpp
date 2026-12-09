/*
 * This file is part of the ZombieVerter project.
 *
 * VW MEB DC/DC converter: shows the readings VagMqbEvo decodes.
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
#include "dcdc/MebDCDC.h"
#include "params.h"
#include "vag/vag_mqbevo.h"

void MebDCDC::Task100Ms() {
  const VagMqbEvo &v = vagMqbEvo;
  bool hv = v.DcdcHvFresh();

  Param::SetInt(Param::MqbDcdcSt,
                v.DcdcFresh() ? v.dcdc04.mode : (uint8_t)VagFrames::DCDC_INIT);
  Param::SetFloat(Param::MqbUDcdc, hv ? v.dcdc01.hvVoltage_dV / 10.0f : 0);
  Param::SetFloat(Param::U12V, hv ? v.dcdc01.lvVoltage_dV / 10.0f : 0);
  Param::SetFloat(Param::I12V, hv ? v.dcdc01.lvCurrent_A : 0);
  if (v.Fresh(v.rxDcdc03))
    Param::SetFloat(Param::DCDC_Temp, v.dcdcTemp_C);
}
