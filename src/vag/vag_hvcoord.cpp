/*
 * This file is part of the ZombieVerter project.
 *
 * High-voltage coordinator for the VW MQB Evo pack and the MEB DC/DC.
 * Step order from Battery-Emulator PR #3021 (GPL-3.0); see vag_hvcoord.h
 * for what was added.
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
#include "vag/vag_hvcoord.h"

using namespace VagFrames;

namespace VagHv {

/* What PackFaults() expects of the pack mode */
enum Phase { PH_OPEN, PH_CLOSING, PH_CLOSED, PH_STOPPING };

static uint8_t PackMode(const Inputs &in) {
  return in.packMode == BMS_HV_ACTIVE ? BMS_HV_ACTIVE : BMS_AC_CHARGING;
}

static int16_t Diff(int32_t a, int32_t b) {
  int32_t d = a - b;
  return (int16_t)(d < 0 ? -d : d);
}

Coordinator::Coordinator() {
  state = IDLE;
  stepTicks = 0;
  isoTicks = 0;
  matchTicks = 0;
  overTicks = 0;
  isoOn = false;
  out.state = IDLE;
  out.faults = F_NONE;
  out.failState = IDLE;
  out.dcdcWarning = false;
  out.hvk.bmsMode = BMS_HV_OFF;
  out.hvk.dcdcMode = DCDC_STANDBY;
  out.hvk.precharge = false;
  out.hvk.bordnetz = false;
  out.hvk.idle = true;
  out.hvk.isoMeasure = false;
}

void Coordinator::Enter(State s) {
  state = s;
  stepTicks = 0;
  matchTicks = 0;
  overTicks = 0;
  isoTicks = 0;
  isoOn = false;
}

void Coordinator::Fail(uint16_t f) {
  out.faults |= f;
  out.failState = state;
  Enter(FAULT);
}

uint16_t Coordinator::PackFaults(const Inputs &in, int phase) const {
  if (!in.bmsFresh)
    return F_BMS_COMMS;

  uint16_t f = F_NONE;
  const Bms20 &b = in.bms;
  if (b.crash)
    f |= F_CRASH;
  if (b.mode == BMS_ERROR)
    f |= F_BMS_ERROR;
  if (b.hvil == ST_NOK || b.hvil == ST_FAULT)
    f |= F_HVIL;
  if (b.welded == ST_NOK || b.welded == ST_FAULT)
    f |= F_WELDED;
  /* The two shutdown flags only count once the pack is asked to close: what
   * they show while the pack is idle has not been seen on a real pack. */
  if (phase != PH_OPEN) {
    if (b.errShutdownRequest)
      f |= F_SHUTDOWN_REQ;
    if (b.errShutdown)
      f |= F_BMS_ERROR;
  }
  if (phase == PH_OPEN && b.mode != BMS_HV_OFF && b.mode != BMS_ERROR)
    f |= F_PACK_DROPPED;
  if (phase == PH_CLOSED && b.mode != PackMode(in))
    f |= F_PACK_DROPPED;
  return f;
}

uint16_t Coordinator::DcdcFaults(const Inputs &in) const {
  if (!in.dcdcFresh)
    return F_DCDC_COMMS;
  if (in.dcdc.mode == DCDC_ERROR)
    return F_DCDC_ERROR;
  return F_NONE;
}

bool Coordinator::PackVoltageOk(const Inputs &in) const {
  return in.bmsFresh && in.bms.analogValid &&
         in.bms.packVoltage_dV >= PACK_MIN_DV &&
         in.bms.packVoltage_dV <= PACK_MAX_DV;
}

/* Precharge ceiling: either reading more than 10 V above the pack for
 * 100 ms. The DC/DC is meant to stop at the pack voltage by itself. */
bool Coordinator::Overvoltage(const Inputs &in) {
  int32_t limit = (int32_t)in.bms.packVoltage_dV + OVERVOLT_MARGIN_DV;
  bool over = (in.dcdcHvFresh && (int32_t)in.dcdcHv_dV > limit) ||
              (in.bms.analogValid && in.bms.linkVoltage_dV > limit);
  if (!over) {
    overTicks = 0;
    return false;
  }
  if (overTicks < OVERVOLT_TICKS)
    overTicks++;
  return overTicks >= OVERVOLT_TICKS;
}

/* Two readings before closing: the DC/DC's bus voltage and the pack's own
 * link voltage both within 10 V of the pack, and the DC/DC says done. */
bool Coordinator::VoltagesMatch(const Inputs &in) const {
  int32_t pack = in.bms.packVoltage_dV;
  return in.dcdc.mode == DCDC_PRECHARGE && in.dcdc.prechargeDone &&
         in.dcdcHvFresh && in.bms.analogValid &&
         Diff(in.dcdcHv_dV, pack) < MATCH_WINDOW_DV &&
         Diff(in.bms.linkVoltage_dV, pack) < MATCH_WINDOW_DV;
}

void Coordinator::Tick(const Inputs &in) {
  if (stepTicks < 0xFFFF)
    stepTicks++;
  out.dcdcWarning = false;
  uint16_t f;

  switch (state) {
  case IDLE:
    if (in.hvRequest) {
      out.faults = F_NONE;
      out.failState = IDLE;
      Enter(WAIT_START);
    }
    break;

  case WAIT_START:
    if (!in.hvRequest) {
      Enter(IDLE);
      break;
    }
    if (!in.dcdcConfigured) {
      Fail(F_NO_DCDC);
      break;
    }
    /* Faults that waiting will not cure stop the start at once */
    f = in.bmsFresh ? PackFaults(in, PH_OPEN) &
                          (F_CRASH | F_HVIL | F_WELDED | F_BMS_ERROR)
                    : F_NONE;
    if (f) {
      Fail(f);
      break;
    }
    if (in.bmsFresh && in.bmsUptime >= BMS_UPTIME_MIN &&
        in.bms.mode == BMS_HV_OFF && PackVoltageOk(in) && in.dcdcFresh &&
        in.dcdc.mode == DCDC_STANDBY) {
      Enter(REQ_PRECHARGE);
    } else if (stepTicks >= START_TIMEOUT) {
      f = F_TIMEOUT;
      if (!in.bmsFresh)
        f |= F_BMS_COMMS;
      else if (in.bms.analogValid && !PackVoltageOk(in))
        f |= F_PACK_VOLTAGE;
      f |= DcdcFaults(in);
      Fail(f);
    }
    break;

  case REQ_PRECHARGE:
    if (!in.hvRequest) {
      Enter(IDLE); // nothing closed yet
      break;
    }
    f = PackFaults(in, PH_OPEN) | DcdcFaults(in);
    if (!PackVoltageOk(in))
      f |= F_PACK_VOLTAGE;
    if (f)
      Fail(f);
    else if (in.dcdc.mode == DCDC_PRECHARGE)
      Enter(PRECHARGING);
    else if (stepTicks >= DCDC_MODE_TIMEOUT)
      Fail(F_TIMEOUT);
    break;

  case PRECHARGING:
    if (!in.hvRequest) {
      Enter(IDLE); // nothing closed yet
      break;
    }
    f = PackFaults(in, PH_OPEN) | DcdcFaults(in);
    if (!PackVoltageOk(in))
      f |= F_PACK_VOLTAGE;
    else if (Overvoltage(in))
      f |= F_OVERVOLT;
    if (f) {
      Fail(f);
      break;
    }
    if (VoltagesMatch(in)) {
      if (++matchTicks >= MATCH_TICKS) {
        Enter(PACK_CLOSE);
        break;
      }
    } else {
      matchTicks = 0;
    }
    if (stepTicks >= in.prechargeTicks)
      Fail(F_TIMEOUT);
    break;

  case PACK_CLOSE:
    if (!in.hvRequest) {
      Enter(STOP_DCDC); // the pack may already be closing
      break;
    }
    f = PackFaults(in, PH_CLOSING) | DcdcFaults(in);
    if (!PackVoltageOk(in))
      f |= F_PACK_VOLTAGE;
    else if (Overvoltage(in))
      f |= F_OVERVOLT;
    if (f)
      Fail(f);
    else if (in.bms.mode == PackMode(in))
      Enter(REQ_BUCK);
    else if (stepTicks >= PACK_CLOSE_TIMEOUT)
      Fail(F_TIMEOUT);
    break;

  case REQ_BUCK:
    if (!in.hvRequest) {
      Enter(STOP_DCDC);
      break;
    }
    f = PackFaults(in, PH_CLOSED) | DcdcFaults(in);
    if (f)
      Fail(f);
    else if (in.dcdc.mode == DCDC_BUCK)
      Enter(RUNNING);
    else if (stepTicks >= DCDC_MODE_TIMEOUT)
      Fail(F_TIMEOUT);
    break;

  case RUNNING:
    if (!in.hvRequest) {
      Enter(STOP_DCDC);
      break;
    }
    /* Only the pack can take HV away while running. Losing the DC/DC costs
     * the 12 V supply, not propulsion, so it is reported, not acted on. */
    f = PackFaults(in, PH_CLOSED);
    if (f) {
      Fail(f);
      break;
    }
    out.dcdcWarning = !in.dcdcFresh || in.dcdc.mode != DCDC_BUCK;
    if (in.isoEnable) {
      if (++isoTicks >= ISO_PERIOD) {
        isoTicks = 0;
        isoOn = !isoOn;
      }
    } else {
      isoTicks = 0;
      isoOn = false;
    }
    break;

  case STOP_DCDC:
    /* Ordered shutdown: the DC/DC goes to standby while the pack still
     * holds the bus, so it does not see HV vanish under load (P1BC300). */
    f = PackFaults(in, PH_STOPPING);
    if (f) {
      Fail(f);
      break;
    }
    if (!in.dcdcFresh || in.dcdc.mode != DCDC_BUCK) {
      Enter(STOP_PACK);
    } else if (stepTicks >= DCDC_MODE_TIMEOUT) {
      out.faults |= F_TIMEOUT; // noted, but the pack is opened anyway
      out.failState = STOP_DCDC;
      Enter(STOP_PACK);
    }
    break;

  case STOP_PACK:
    if (!in.bmsFresh) {
      Fail(F_BMS_COMMS);
      break;
    }
    if (in.bms.mode == BMS_HV_OFF || in.bms.mode == BMS_INIT)
      Enter(IDLE);
    else if (stepTicks >= PACK_OPEN_TIMEOUT)
      Fail(F_TIMEOUT);
    break;

  case FAULT:
  default:
    if (!in.hvRequest)
      Enter(IDLE);
    break;
  }

  SetOutputs(in);
}

void Coordinator::SetOutputs(const Inputs &in) {
  Hvk01 &h = out.hvk;
  bool packAsked = state >= PACK_CLOSE && state <= STOP_DCDC;
  bool dcdcPrecharge = state >= REQ_PRECHARGE && state <= PACK_CLOSE;
  bool dcdcBuck = state == REQ_BUCK || state == RUNNING;

  h.bmsMode = packAsked ? PackMode(in) : (uint8_t)BMS_HV_OFF;
  h.dcdcMode = dcdcPrecharge ? DCDC_PRECHARGE
               : dcdcBuck    ? DCDC_BUCK
                             : DCDC_STANDBY;
  h.precharge = state >= PRECHARGING && state <= REQ_BUCK;
  /* HV_Bordnetz_aktiv only once the pack confirms the mode, never during
   * precharge */
  h.bordnetz = packAsked && in.bmsFresh && in.bms.mode == PackMode(in);
  h.idle = state == IDLE || state == WAIT_START || state == FAULT;
  h.isoMeasure = state == RUNNING && isoOn;
  out.state = state;
}

} // namespace VagHv
