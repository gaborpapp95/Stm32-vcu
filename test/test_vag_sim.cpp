/*
 * This file is part of the ZombieVerter project.
 *
 * Tests for the VW vehicle frame schedule (VagSim::VehicleSim).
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
#include "vag/vag_vehiclesim.h"
#include <map>
#include <string.h>
#include <vector>

using namespace std;
using namespace VagFrames;

struct Sent {
  uint32_t id;
  bool ext, fd;
  uint8_t len;
  uint8_t d[64];
};

class RecordingPort : public VagSim::Port {
public:
  vector<Sent> frames;
  bool Send(uint32_t id, bool ext, bool fd, const uint8_t *data,
            uint8_t len) override {
    Sent s;
    s.id = id;
    s.ext = ext;
    s.fd = fd;
    s.len = len;
    memcpy(s.d, data, len);
    frames.push_back(s);
    return true;
  }
  bool Online() override { return true; }
  vector<Sent> Of(uint32_t id) const {
    vector<Sent> r;
    for (const Sent &s : frames)
      if (s.id == id)
        r.push_back(s);
    return r;
  }
};

static VagSim::Inputs DefaultInputs() {
  VagSim::Inputs in;
  in.packVoltage_dV = 3530;
  in.kl15 = true;
  in.dcdc = true;
  in.dcdcBuck = false;
  in.lvSetpoint_mV = 14000;
  in.hvk = {BMS_HV_OFF, DCDC_STANDBY, false, false, true, false};
  return in;
}

static void RunOneSecond(VagSim::VehicleSim &sim, RecordingPort &port,
                         const VagSim::Inputs &in) {
  for (int i = 0; i < 100; i++)
    sim.Tick(port, in);
}

static void TestSlotLoad() {
  /* At most three frames in any 10 ms slot */
  int load[100] = {0};
  for (uint8_t i = 0; i < VagSim::VehicleSim::FrameCount(); i++) {
    uint8_t p = VagSim::VehicleSim::FramePeriod(i);
    uint8_t ph = VagSim::VehicleSim::FramePhase(i);
    ASSERT(100 % p == 0);
    for (int s = 0; s < 100; s++)
      if (s % p == ph % p)
        load[s]++;
  }
  int worst = 0;
  for (int s = 0; s < 100; s++)
    worst = load[s] > worst ? load[s] : worst;
  ASSERT(worst <= 3);
}

static void TestRatesAndCrc() {
  VagSim::VehicleSim sim;
  RecordingPort port;
  RunOneSecond(sim, port, DefaultInputs());

  ASSERT(port.Of(0x0FD).size() == 50);     // ESP_21, 20 ms
  ASSERT(port.Of(0x040).size() == 25);     // Airbag_01, 40 ms
  ASSERT(port.Of(0x0C0).size() == 20);     // EM1_01, 50 ms
  ASSERT(port.Of(0x20F).size() == 20);     // NVEM_10, 50 ms
  ASSERT(port.Of(0x503).size() == 10);     // HVK_01, 100 ms
  ASSERT(port.Of(0x1B000010).size() == 5); // NMH_Gateway, 200 ms
  ASSERT(port.Of(0x5BB).size() == 2);      // keep-alive, 500 ms
  ASSERT(port.Of(0x6B2).size() == 1);      // Diagnose_01, 1 s
  ASSERT(port.Of(0x1B0000B9).empty());     // no DC/DC impersonation
  ASSERT(port.frames.size() == 233);

  /* Every E2E frame checks out and its counter steps by one */
  int bad = 0;
  map<uint32_t, int> last;
  for (const Sent &s : port.frames) {
    /* MSG_HYB_30 has a CRC profile but is sent without, like
     * Battery-Emulator does */
    if (!VagE2E::HasProfile(s.id) || s.id == 0x153)
      continue;
    if (!VagE2E::Check(s.id, s.d, s.len))
      bad++;
    int c = VagE2E::Counter(s.d);
    if (last.count(s.id) && c != ((last[s.id] + 1) & 0x0F))
      bad++;
    last[s.id] = c;
  }
  ASSERT(bad == 0);
  ASSERT(last.size() == 10);
}

static void TestFrameShapes() {
  VagSim::VehicleSim sim;
  RecordingPort port;
  RunOneSecond(sim, port, DefaultInputs());

  ASSERT(port.Of(0x0C0)[0].len == 32 && port.Of(0x271)[0].len == 32 &&
         port.Of(0x14C)[0].len == 32);
  ASSERT(port.Of(0x3C0)[0].len == 4);
  /* NMH frames and Kombi_02 are classic CAN on the FD bus */
  ASSERT(!port.Of(0x1B000046)[0].fd && port.Of(0x1B000046)[0].ext);
  ASSERT(!port.Of(0x6B7)[0].fd && !port.Of(0x6B7)[0].ext);
  ASSERT(port.Of(0x503)[0].fd && !port.Of(0x503)[0].ext);
  ASSERT(port.Of(0x12DD5513)[0].ext && port.Of(0x12DD5513)[0].fd);
}

static void TestDynamicBytes() {
  VagSim::VehicleSim sim;
  RecordingPort port;
  VagSim::Inputs in = DefaultInputs();
  RunOneSecond(sim, port, in);

  /* EM1_01: 353.0 V at 0.25 V per bit = 0x584 */
  const Sent &em = port.Of(0x0C0)[0];
  ASSERT(em.d[7] == 0x84 && (em.d[8] & 0x0F) == 0x05);

  /* Airbag_01 byte 7 counts every other frame */
  vector<Sent> ab = port.Of(0x040);
  ASSERT(ab[0].d[7] == 0 && ab[1].d[7] == 0 && ab[2].d[7] == 1 &&
         ab[3].d[7] == 1 && ab[4].d[7] == 2);

  /* KL15 */
  ASSERT(port.Of(0x3C0)[0].d[2] == 0x02);
  ASSERT(port.Of(0x1B000010)[0].d[3] == 0x51);

  /* NVEM_10 sends the 10.6 V floor unless the DC/DC is asked to buck */
  ASSERT(port.Of(0x20F)[0].d[7] == 0);

  port.frames.clear();
  in.kl15 = false;
  in.dcdcBuck = true;
  in.hvk = {BMS_AC_CHARGING, DCDC_BUCK, false, true, false, false};
  RunOneSecond(sim, port, in);
  ASSERT(port.Of(0x3C0)[0].d[2] == 0x00);
  ASSERT(port.Of(0x1B000010)[0].d[3] == 0x00);
  ASSERT(port.Of(0x20F)[0].d[7] == 136); // 14.0 V
  ASSERT(port.Of(0x503)[0].d[3] == 0xD4 && port.Of(0x503)[0].d[5] == 0x42);
}

static void TestWithoutDcdc() {
  VagSim::VehicleSim sim;
  RecordingPort port;
  VagSim::Inputs in = DefaultInputs();
  in.dcdc = false;
  RunOneSecond(sim, port, in);
  ASSERT(port.Of(0x20F).empty() && port.Of(0x5BB).empty());
  ASSERT(port.Of(0x503).size() == 10);
}

static void TestNoPortCountsDrops() {
  VagSim::VehicleSim sim;
  VagSim::Port none; // stands in until the CAN4 driver exists
  for (int i = 0; i < 100; i++)
    sim.Tick(none, DefaultInputs());
  ASSERT(sim.Dropped() == 233);
}

void VagSimTest::RunTest() {
  TestSlotLoad();
  TestRatesAndCrc();
  TestFrameShapes();
  TestDynamicBytes();
  TestWithoutDcdc();
  TestNoPortCountsDrops();
}
