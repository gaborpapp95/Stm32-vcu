/*
 * This file is part of the ZombieVerter project.
 *
 * VW MQB Evo hybrid pack: parameter and opmode glue for VagMqbEvo.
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
#include "bms/mqbevobms.h"
#include "errormessage.h"
#include "params.h"
#include "vag/vag_mqbevo.h"

using namespace VagFrames;

/* HV is wanted in every opmode that closes contactors. MOD_OFF (also while
 * its relay delay runs) and MOD_PCHFAIL ask for HV off. */
static bool HvRequested(int opmode) {
  return opmode == MOD_PRECHARGE || opmode == MOD_RUN || opmode == MOD_CHARGE ||
         opmode == MOD_MAINTAIN || opmode == MOD_PREHEAT;
}

/* Below 1 A a pack limit would read as "no limit" (0) in the throttle */
static float Limit(uint16_t current_dA) {
  float a = current_dA / 10.0f;
  return a < 0.1f ? 0.1f : a;
}

/* Keep counters inside the parameter range */
static int Cap(uint32_t n) { return n > 1000000 ? 1000000 : (int)n; }

void MqbEvoBms::DeInit() {
  /* Another BMS takes over: its limits are its own */
  Param::SetFloat(Param::BMS_DischLim, 0);
  Param::SetFloat(Param::BMS_RegenLim, 0);
}

float MqbEvoBms::MaxChargeCurrent() {
  if (!vagMqbEvo.BmsFresh() || !vagMqbEvo.Fresh(vagMqbEvo.rxBms21))
    return 0; // stops an AC charge
  return vagMqbEvo.bms21.chgCurrent_dA / 10.0f;
}

void MqbEvoBms::Task10Ms() {
  VagMqbEvo::Config cfg;
  cfg.packMode =
      Param::GetInt(Param::MqbMode) == 1 ? BMS_HV_ACTIVE : BMS_AC_CHARGING;
  cfg.dcdc = Param::GetInt(Param::DCdc_Type) == DCDCModes::DCDCMeb;
  cfg.lvSetpoint_mV = (uint16_t)(Param::GetFloat(Param::DCSetPnt) * 1000);
  cfg.prechargeTicks = (uint16_t)(Param::GetInt(Param::MqbPchTime) * 100);
  cfg.isoEnable = Param::GetInt(Param::MqbIso) != 0;
  vagMqbEvo.Task10Ms(HvRequested(Param::GetInt(Param::opmode)), cfg);
}

bool MqbEvoBms::ReadyForPrecharge() { return !vagMqbEvo.Busy(); }
bool MqbEvoBms::HvActive() { return vagMqbEvo.HvActive(); }
bool MqbEvoBms::HvFailed() { return vagMqbEvo.HvFailed(); }

void MqbEvoBms::Task100Ms() {
  const VagMqbEvo &v = vagMqbEvo;
  const VagHv::Outputs &o = v.Coordinator().Out();
  bool live = v.BmsFresh() && v.bms20.analogValid;
  float pack = live ? v.bms20.packVoltage_dV / 10.0f : 0;
  float link = live ? v.bms20.linkVoltage_dV / 10.0f : 0;

  Param::SetFloat(Param::udc2, pack);
  Param::SetFloat(Param::MqbULink, link);
  if (Param::GetInt(Param::ShuntType) == 0) {
    /* No shunt: the pack measures the bus outside its contactors */
    Param::SetFloat(Param::udc, link);
    Param::SetFloat(Param::idc, live ? v.bms20.current_dA / 10.0f : 0);
  }
  /* As the STW BMS does: the precharge target follows the pack. Only
   * written while the pack voltage is known. */
  if (pack >= VagHv::PACK_MIN_DV / 10)
    Param::SetFloat(Param::udcsw, pack - 30);

  bool cells = v.Fresh(v.rxBms11);
  Param::SetFloat(Param::BMS_Vmin, cells ? v.bms11.cellMin_mV / 1000.0f : 0);
  Param::SetFloat(Param::BMS_Vmax, cells ? v.bms11.cellMax_mV / 1000.0f : 0);
  Param::SetFloat(Param::BMS_Tmin, cells ? v.bms11.tMin_dC / 10.0f : 0);
  Param::SetFloat(Param::BMS_Tmax, cells ? v.bms11.tMax_dC / 10.0f : 0);
  if (v.Fresh(v.rxBms25))
    Param::SetFloat(Param::BMS_Tavg, v.bms25.temp_dC / 10.0f);
  if (v.Fresh(v.rxBms22))
    Param::SetFloat(Param::SOC, v.bms22.soc_x20 / 20.0f);
  if (v.Fresh(v.rxBms24))
    Param::SetFloat(Param::BMS_Isolation, v.bms24.iso_kOhm * 1000.0f);

  bool limits = v.Fresh(v.rxBms21);
  Param::SetFloat(Param::BMS_MaxInput,
                  limits ? v.bms21.chgPower_W / 1000.0f : 0);
  Param::SetFloat(Param::BMS_MaxOutput,
                  limits ? v.bms21.disPower_W / 1000.0f : 0);
  Param::SetFloat(Param::BMS_ChargeLim, MaxChargeCurrent());
  /* Throttle derating: the lower of idcmax/idcmin and these. 0 = no limit
   * from the pack, so a stale BMS_21 leaves only the parameters. */
  Param::SetFloat(Param::BMS_DischLim,
                  limits ? Limit(v.bms21.disCurrent_dA) : 0);
  Param::SetFloat(Param::BMS_RegenLim,
                  limits ? Limit(v.bms21.chgCurrent_dA) : 0);

  Param::SetInt(Param::MqbState, o.state);
  Param::SetInt(Param::MqbFault, o.faults);
  Param::SetInt(Param::MqbFailSt, o.failState);
  Param::SetInt(Param::MqbPackSt,
                v.BmsFresh() ? v.bms20.mode : (uint8_t)BMS_INIT);
  Param::SetInt(Param::MqbCrcErr, Cap(v.crcErrors));
  Param::SetInt(Param::MqbTxDrop, Cap(v.Dropped()));

  if (o.faults & VagHv::F_BMS_COMMS)
    ErrorMessage::Post(ERR_BMSCOMM);
  if (o.faults & VagHv::F_HVIL)
    ErrorMessage::Post(ERR_HVILERR);
}
