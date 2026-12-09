/*
 * This file is part of the ZombieVerter project.
 *
 * The VW MQB Evo pack and the MEB DC/DC as one HV system; see vag_mqbevo.h.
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
#include "vag/vag_mqbevo.h"
#include "vag/vag_e2e.h"
#include <string.h>

using namespace VagFrames;

/* Drops every frame until the CAN4 driver registers its port */
static VagSim::Port noPort;

VagMqbEvo vagMqbEvo;

VagMqbEvo::VagMqbEvo() {
  port = &noPort;
  memset(&bms20, 0, sizeof(bms20));
  bms20.mode = BMS_INIT;
  memset(&bms04, 0, sizeof(bms04));
  memset(&bms11, 0, sizeof(bms11));
  memset(&bms21, 0, sizeof(bms21));
  memset(&bms22, 0, sizeof(bms22));
  memset(&bms24, 0, sizeof(bms24));
  memset(&bms25, 0, sizeof(bms25));
  memset(&dcdc01, 0, sizeof(dcdc01));
  dcdc04.mode = DCDC_INIT;
  dcdc04.prechargeDone = false;
  dcdcTemp_C = 0;
  rxBms20 = rxBms04 = rxBms11 = rxBms21 = rxBms22 = rxBms24 = rxBms25 = NEVER;
  rxDcdc01 = rxDcdc03 = rxDcdc04 = NEVER;
  crcErrors = 0;
  now = 0;
  bmsUptime = 0;
  lastCtrBms20 = 0xFF;
  lastCtrDcdc04 = 0xFF;
}

/* E2E-protected frames must carry a good CRC and a counter that moved on;
 * a sender stuck on one frame must not look alive. */
bool VagMqbEvo::Accept(uint32_t id, const uint8_t *data, uint8_t len,
                       uint8_t &last) {
  if (len < 2 || !VagE2E::Check(id, data, len)) {
    crcErrors++;
    return false;
  }
  uint8_t ctr = VagE2E::Counter(data);
  if (ctr == last) {
    crcErrors++;
    return false;
  }
  last = ctr;
  return true;
}

void VagMqbEvo::Receive(uint32_t id, const uint8_t *d, uint8_t len) {
  static uint8_t noCounter; // frames whose counter is not tracked

  switch (id) {
  case ID_BMS_20:
    if (Accept(id, d, len, lastCtrBms20) && DecodeBms20(d, len, bms20))
      rxBms20 = now;
    break;
  case ID_DCDC_04:
    if (Accept(id, d, len, lastCtrDcdc04) && DecodeDcdc04(d, len, dcdc04))
      rxDcdc04 = now;
    break;
  case ID_BMS_04:
  case ID_BMS_11:
    /* CRC checked, as in Battery-Emulator; counters not tracked */
    noCounter = 0xFF;
    if (!Accept(id, d, len, noCounter))
      break;
    if (id == ID_BMS_04 && DecodeBms04(d, len, bms04))
      rxBms04 = now;
    else if (id == ID_BMS_11 && DecodeBms11(d, len, bms11))
      rxBms11 = now;
    break;
  case ID_BMS_21:
    if (DecodeBms21(d, len, bms21))
      rxBms21 = now;
    break;
  case ID_BMS_22:
    if (DecodeBms22(d, len, bms22))
      rxBms22 = now;
    break;
  case ID_BMS_24:
    if (DecodeBms24(d, len, bms24))
      rxBms24 = now;
    break;
  case ID_BMS_25:
    if (DecodeBms25(d, len, bms25))
      rxBms25 = now;
    break;
  case ID_DCDC_01:
    if (DecodeDcdc01(d, len, dcdc01))
      rxDcdc01 = now;
    break;
  case ID_DCDC_03:
    if (DecodeDcdc03(d, len, dcdcTemp_C))
      rxDcdc03 = now;
    break;
  default:
    break;
  }
}

void VagMqbEvo::Task10Ms(bool hvRequest, const Config &cfg) {
  now++;

  bool bmsFresh = BmsFresh();
  if (!bmsFresh)
    bmsUptime = 0;
  else if (bmsUptime < 0xFFFF)
    bmsUptime++;

  VagHv::Inputs in;
  in.hvRequest = hvRequest;
  in.dcdcConfigured = cfg.dcdc;
  in.packMode = cfg.packMode;
  in.prechargeTicks = cfg.prechargeTicks;
  in.isoEnable = cfg.isoEnable;
  in.bmsFresh = bmsFresh;
  in.bmsUptime = bmsUptime;
  in.bms = bms20;
  in.dcdcFresh = DcdcFresh();
  in.dcdc = dcdc04;
  in.dcdcHvFresh = DcdcHvFresh();
  in.dcdcHv_dV = dcdc01.hvVoltage_dV;
  coord.Tick(in);

  const VagHv::Outputs &o = coord.Out();
  VagSim::Inputs s;
  s.packVoltage_dV = bmsFresh ? bms20.packVoltage_dV : 0;
  /* Battery-Emulator's rule: KL15 on once the pack is awake */
  s.kl15 = bmsFresh && bms20.mode != BMS_INIT;
  s.dcdc = cfg.dcdc;
  s.dcdcBuck = o.hvk.dcdcMode == DCDC_BUCK;
  s.lvSetpoint_mV = cfg.lvSetpoint_mV;
  s.hvk = o.hvk;
  sim.Tick(*port, s);
}
