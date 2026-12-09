/*
 * This file is part of the ZombieVerter project.
 *
 * Closed-loop tests of the MQB Evo / MEB DC/DC bring-up: VagMqbEvo talks to
 * a simple model of the pack and the DC/DC through real frames (CRC,
 * counters, bit layouts), and faults are injected into the model.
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
#include "test_list.h"
#include "vag/vag_e2e.h"
#include "vag/vag_mqbevo.h"
#include <stdlib.h>
#include <string.h>
#include <vector>

using namespace std;
using namespace VagFrames;
using namespace VagHv;

/* What the ZombieVerter asked for in one HVK_01 frame */
struct Request {
  int tick;
  uint8_t bmsMode, dcdcMode;
  bool precharge, bordnetz, iso, crcOk;
  int32_t bus_dV; // bus voltage in the model when it was sent
};

/* The pack and the DC/DC, with switches for injecting faults */
struct Plant : public VagSim::Port {
  // fault injection
  uint16_t pack_dV = 3530;
  int bmsWakeTicks = 30;
  bool bmsSilent = false, bmsFrozen = false, bmsBadCrcOnce = false;
  bool welded = false, crash = false, shutdownReq = false;
  bool refuseClose = false;
  bool dcdcSilent = false;
  int overshoot_dV = 0;
  bool noPrechargeFlag = false;
  bool linkReadsZero = false;

  // state
  int t = 0;
  uint8_t bmsMode = BMS_INIT;
  bool closed = false;
  int bmsTimer = 0;
  uint8_t dcdcMode = DCDC_INIT;
  uint8_t dcdcTarget = DCDC_STANDBY;
  int dcdcTimer = 0;
  int32_t bus_dV = 0;
  uint8_t ctrBms = 0, ctrDcdc = 0;
  Request last = {0, BMS_HV_OFF, DCDC_STANDBY, false, false, false, true, 0};
  vector<Request> log;

  bool Send(uint32_t id, bool, bool, const uint8_t *d, uint8_t len) override {
    if (id == 0x503) {
      Request r;
      r.tick = t;
      r.bmsMode = d[3] & 0x07;
      r.dcdcMode = (d[3] >> 3) & 0x07;
      r.precharge = (d[1] & 0x80) != 0;
      r.bordnetz = d[5] == 0x42;
      r.iso = (d[6] & 0x04) != 0;
      r.crcOk = VagE2E::Check(id, d, len);
      r.bus_dV = bus_dV;
      last = r;
      log.push_back(r);
    }
    return true;
  }
  bool Online() override { return true; }

  bool PackOk() const { return pack_dV > 0; }
  bool PrechargeDone() const {
    return dcdcMode == DCDC_PRECHARGE && !noPrechargeFlag &&
           abs(bus_dV - (pack_dV + overshoot_dV)) < 30;
  }

  void Step() {
    t++;
    /* Pack: wakes into HV off, closes when asked and the bus matches */
    if (t < bmsWakeTicks) {
      bmsMode = BMS_INIT;
    } else if (!closed) {
      bmsMode = BMS_HV_OFF;
      bool asked =
          last.bmsMode == BMS_AC_CHARGING || last.bmsMode == BMS_HV_ACTIVE;
      if (asked && !refuseClose && abs(bus_dV - pack_dV) < 200) {
        if (++bmsTimer >= 5) {
          closed = true;
          bmsMode = last.bmsMode;
          bmsTimer = 0;
        }
      } else {
        bmsTimer = 0;
      }
    } else if (last.bmsMode == BMS_HV_OFF) {
      if (++bmsTimer >= 5) {
        closed = false;
        bmsMode = BMS_HV_OFF;
        bmsTimer = 0;
      }
    }

    /* DC/DC: standby after start-up, follows the request 3 ticks later */
    if (t == 10)
      dcdcMode = DCDC_STANDBY;
    if (t > 10) {
      if (last.dcdcMode != dcdcTarget) {
        dcdcTarget = last.dcdcMode;
        dcdcTimer = 0;
      }
      if (dcdcMode != dcdcTarget && ++dcdcTimer >= 3)
        dcdcMode = dcdcTarget;
    }

    /* Bus: the pack holds it when closed, the DC/DC ramps it 30 V per
     * 10 ms towards the pack voltage (plus any overshoot), else it bleeds */
    if (closed) {
      bus_dV = pack_dV;
    } else if (dcdcMode == DCDC_PRECHARGE) {
      int32_t target = pack_dV + overshoot_dV;
      bus_dV += bus_dV + 300 < target ? 300 : target - bus_dV;
    } else if (bus_dV > 0) {
      bus_dV -= bus_dV > 5 ? 5 : bus_dV;
    }
  }

  void SendBms20(VagMqbEvo &sys) {
    if (bmsSilent)
      return;
    uint8_t d[8] = {0};
    int32_t link = linkReadsZero ? 0 : bus_dV;
    uint32_t L = (uint32_t)(link / 5 + 2000);
    uint32_t P = (uint32_t)(pack_dV * 2 / 5);
    uint16_t I = 16300;
    d[1] = (welded ? 2 : 1) << 5;
    d[2] = bmsMode | (1 << 3) | (shutdownReq ? 0x40 : 0);
    d[3] = I & 0xFF;
    d[4] = ((I >> 8) & 0x7F) | (crash ? 0x80 : 0);
    d[5] = L & 0xFF;
    d[6] = ((L >> 8) & 0x0F) | ((P & 0x0F) << 4);
    d[7] = (P >> 4) & 0xFF;
    VagE2E::Seal(0x0CF, d, 8, ctrBms);
    if (!bmsFrozen)
      ctrBms = (ctrBms + 1) & 0x0F;
    if (bmsBadCrcOnce) {
      d[0] ^= 0x55;
      bmsBadCrcOnce = false;
    }
    sys.Receive(0x0CF, d, 8);
  }

  void SendDcdc(VagMqbEvo &sys) {
    if (dcdcSilent || t < 5)
      return;
    uint8_t d[8] = {0, 0, 0, 0, 0, 0, 0x1F, 0x64};
    d[4] = PrechargeDone() ? 0x44 : 0x20;
    d[5] = 0xF0 | (dcdcMode << 1);
    VagE2E::Seal(0x0F7, d, 8, ctrDcdc);
    ctrDcdc = (ctrDcdc + 1) & 0x0F;
    sys.Receive(0x0F7, d, 8);

    if (t % 5 == 0) {
      uint32_t raw = (uint32_t)(bus_dV * 2 / 5);
      uint8_t h[8] = {0,
                      (uint8_t)((raw & 0x0F) << 4),
                      (uint8_t)(raw >> 4),
                      0,
                      0xF8,
                      0x07,
                      0,
                      140};
      sys.Receive(0x2AE, h, 8);
    }
  }
};

struct Rig {
  Plant plant;
  VagMqbEvo sys;
  VagMqbEvo::Config cfg;
  bool hvRequest = true;
  vector<State> states; // each state once, in order of first visit
  int firstFresh = -1;

  Rig() {
    sys.SetPort(&plant);
    cfg.packMode = BMS_AC_CHARGING;
    cfg.dcdc = true;
    cfg.lvSetpoint_mV = 14000;
    cfg.prechargeTicks = 500;
    cfg.isoEnable = true;
  }

  State St() const { return sys.Coordinator().Out().state; }
  uint16_t Faults() const { return sys.Coordinator().Out().faults; }
  State FailSt() const { return sys.Coordinator().Out().failState; }

  void Tick() {
    plant.Step();
    plant.SendBms20(sys);
    plant.SendDcdc(sys);
    sys.Task10Ms(hvRequest, cfg);
    if (firstFresh < 0 && sys.BmsFresh())
      firstFresh = plant.t;
    if (states.empty() || states.back() != St())
      states.push_back(St());
  }
  /* Run until the state is s, at most n ticks; true if reached */
  bool RunUntil(State s, int n) {
    for (int i = 0; i < n; i++) {
      Tick();
      if (St() == s)
        return true;
    }
    return false;
  }
  void Run(int n) {
    for (int i = 0; i < n; i++)
      Tick();
  }
  bool Asked(uint8_t bmsMode) const {
    for (const Request &r : plant.log)
      if (r.bmsMode == bmsMode)
        return true;
    return false;
  }
  const Request *FirstWith(uint8_t bmsMode, int dcdcMode, int after) const {
    for (const Request &r : plant.log)
      if (r.tick > after && r.bmsMode == bmsMode &&
          (dcdcMode < 0 || r.dcdcMode == dcdcMode))
        return &r;
    return 0;
  }
};

static void TestBringUpAndOrderedShutdown() {
  Rig rig;
  ASSERT(rig.RunUntil(RUNNING, 1000));
  ASSERT(rig.Faults() == F_NONE && rig.sys.HvActive() && !rig.sys.Busy());

  State expect[] = {WAIT_START, REQ_PRECHARGE, PRECHARGING,
                    PACK_CLOSE, REQ_BUCK,      RUNNING};
  ASSERT(rig.states.size() == 6 &&
         memcmp(&rig.states[0], expect, sizeof(expect)) == 0);

  /* The pack was asked to close only with the bus at pack voltage, after
   * the pack had been awake for a second */
  const Request *close = rig.FirstWith(BMS_AC_CHARGING, -1, 0);
  ASSERT(close && abs(close->bus_dV - 3530) < 100);
  const Request *pch = rig.FirstWith(BMS_HV_OFF, DCDC_PRECHARGE, 0);
  ASSERT(pch && pch->tick - rig.firstFresh >= BMS_UPTIME_MIN);

  /* HV_Bordnetz only once the pack confirms, never during precharge;
   * every HVK_01 carries a good CRC */
  bool early = false, crc = true;
  for (const Request &r : rig.plant.log) {
    if (r.bordnetz && r.bmsMode == BMS_HV_OFF)
      early = true;
    crc = crc && r.crcOk;
  }
  ASSERT(!early && crc);
  rig.Run(10); // next HVK_01: precharge bit cleared
  ASSERT(rig.plant.last.dcdcMode == DCDC_BUCK && !rig.plant.last.precharge &&
         rig.plant.last.bordnetz);

  /* Key off: DC/DC to standby while the pack is still asked to stay
   * closed, then the pack opens */
  int off = rig.plant.t;
  rig.hvRequest = false;
  ASSERT(rig.RunUntil(IDLE, 1000));
  const Request *dcdcOff = rig.FirstWith(BMS_AC_CHARGING, DCDC_STANDBY, off);
  const Request *packOff = rig.FirstWith(BMS_HV_OFF, -1, off);
  ASSERT(dcdcOff && packOff && dcdcOff->tick < packOff->tick);
  ASSERT(!rig.plant.closed && rig.Faults() == F_NONE);
}

static void TestOvershootStopsPrecharge() {
  Rig rig;
  rig.plant.overshoot_dV = 250; // DC/DC runs 25 V past the pack
  ASSERT(rig.RunUntil(FAULT, 1000));
  ASSERT((rig.Faults() & F_OVERVOLT) && rig.FailSt() == PRECHARGING);
  ASSERT(!rig.Asked(BMS_AC_CHARGING));
  rig.Run(20);
  ASSERT(rig.plant.last.dcdcMode == DCDC_STANDBY &&
         rig.plant.last.bmsMode == BMS_HV_OFF);
  /* Held until the request drops */
  ASSERT(rig.St() == FAULT && rig.sys.HvFailed());
  rig.hvRequest = false;
  rig.Run(1);
  ASSERT(rig.St() == IDLE && (rig.Faults() & F_OVERVOLT));
}

static void TestNeedsBothVoltagesAndFlag() {
  Rig a;
  a.plant.linkReadsZero = true; // the pack's own link reading disagrees
  ASSERT(a.RunUntil(FAULT, 1000));
  ASSERT(a.Faults() == F_TIMEOUT && a.FailSt() == PRECHARGING);
  ASSERT(!a.Asked(BMS_AC_CHARGING));

  Rig b;
  b.plant.noPrechargeFlag = true;
  b.cfg.prechargeTicks = 300;
  ASSERT(b.RunUntil(FAULT, 1000));
  ASSERT(b.Faults() == F_TIMEOUT && b.FailSt() == PRECHARGING);
  ASSERT(!b.Asked(BMS_AC_CHARGING));
}

static void TestPackRefusesToClose() {
  Rig rig;
  rig.plant.refuseClose = true;
  ASSERT(rig.RunUntil(FAULT, 2000));
  ASSERT(rig.Faults() == F_TIMEOUT && rig.FailSt() == PACK_CLOSE);
  /* Both off in the same frame */
  rig.Run(10);
  ASSERT(rig.plant.last.bmsMode == BMS_HV_OFF &&
         rig.plant.last.dcdcMode == DCDC_STANDBY);
}

static void TestStartBlockers() {
  Rig w;
  w.plant.welded = true;
  ASSERT(w.RunUntil(FAULT, 1000));
  ASSERT(w.Faults() == F_WELDED && w.FailSt() == WAIT_START);
  ASSERT(w.FirstWith(BMS_HV_OFF, DCDC_PRECHARGE, 0) == 0);

  Rig n;
  n.cfg.dcdc = false;
  n.Run(2);
  ASSERT(n.St() == FAULT && n.Faults() == F_NO_DCDC);

  Rig s;
  s.plant.dcdcSilent = true;
  ASSERT(s.RunUntil(FAULT, 1000));
  ASSERT(s.Faults() == (F_TIMEOUT | F_DCDC_COMMS) && s.FailSt() == WAIT_START &&
         s.plant.t >= START_TIMEOUT);
}

static void TestRunningFaults() {
  struct Case {
    int what;
    uint16_t fault;
  } cases[] = {
      {0, F_CRASH}, {1, F_SHUTDOWN_REQ}, {2, F_BMS_COMMS}, {3, F_BMS_COMMS}};
  for (const Case &c : cases) {
    Rig rig;
    ASSERT(rig.RunUntil(RUNNING, 1000));
    if (c.what == 0)
      rig.plant.crash = true;
    if (c.what == 1)
      rig.plant.shutdownReq = true;
    if (c.what == 2)
      rig.plant.bmsSilent = true;
    if (c.what == 3)
      rig.plant.bmsFrozen = true; // counter stops: not alive
    int t0 = rig.plant.t;
    ASSERT(rig.RunUntil(FAULT, 50));
    ASSERT((rig.Faults() & c.fault) && rig.FailSt() == RUNNING);
    /* Crash and shutdown request act at once; lost frames after
     * FAST_TIMEOUT */
    ASSERT(rig.plant.t - t0 <= (c.what < 2 ? 1 : 12));
    ASSERT(rig.sys.HvFailed());
  }
}

static void TestDcdcLossKeepsHv() {
  Rig rig;
  ASSERT(rig.RunUntil(RUNNING, 1000));
  rig.plant.dcdcSilent = true;
  rig.Run(100);
  ASSERT(rig.St() == RUNNING && rig.sys.Coordinator().Out().dcdcWarning);
}

static void TestIsolationRequest() {
  Rig rig;
  ASSERT(rig.RunUntil(RUNNING, 1000));
  int t0 = rig.plant.t;
  rig.Run(ISO_PERIOD + 10);
  const Request *on = 0;
  for (const Request &r : rig.plant.log)
    if (r.iso) {
      on = &r;
      break;
    }
  ASSERT(on && on->tick - t0 >= ISO_PERIOD);
}

static void TestBadCrcIsIgnored() {
  Rig rig;
  ASSERT(rig.RunUntil(RUNNING, 1000));
  rig.plant.bmsBadCrcOnce = true;
  rig.Run(5);
  ASSERT(rig.St() == RUNNING && rig.sys.crcErrors == 1);
}

void VagHvCoordTest::RunTest() {
  TestBringUpAndOrderedShutdown();
  TestOvershootStopsPrecharge();
  TestNeedsBothVoltagesAndFlag();
  TestPackRefusesToClose();
  TestStartBlockers();
  TestRunningFaults();
  TestDcdcLossKeepsHv();
  TestIsolationRequest();
  TestBadCrcIsIgnored();
}
