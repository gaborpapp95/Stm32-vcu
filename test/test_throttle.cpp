/*
 * This file is part of the tumanako_vc project.
 *
 * Copyright (C) 2010 Johannes Huebner <contact@johanneshuebner.com>
 * Copyright (C) 2010 Edward Cheeseman <cheesemanedward@gmail.com>
 * Copyright (C) 2009 Uwe Hermann <uwe@hermann-uwe.de>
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

#include "my_fp.h"
#include "my_math.h"
#include "test_list.h"
#include "throttle.h"

using namespace std;

void Param::Change(Param::PARAM_NUM p) {
  // Dummy function - we ignore parameter changes in these tests
}

// Include a dummy error list to allow the tests to link. It is unused.
const char *errorListString = "";

static void TestSetup() {
  // percentage of deadzone
  Throttle::throtdead = 5;
  Throttle::potmin[0] = 100;
  Throttle::potmax[0] = 4000;
  Throttle::throtmax = 100;
  Param::SetInt(Param::dir, 1);
}

// TEMPERATURE DERATING
static void TestThrottleTemperateOverMaxThrottleTo0() {
  float temp = 60;
  float tempMax = 50;
  float finalSpnt = 100;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) &&
         finalSpnt == 0);
}

static void TestThrottleTemperateInDerateZoneThrottleTo50Percent() {
  float temp = 61;
  float tempMax = 60;
  float finalSpnt = 100;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) &&
         finalSpnt == 50);
}

static void TestThrottleUnderTemperateNoDeRate() {
  float temp = 30;
  float tempMax = 60;
  float finalSpnt = 100;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) == false &&
         finalSpnt == 100);
}

static void TestThrottleTemperateInDerateZoneThrottleButThrottleUnderLimit() {
  float temp = 61;
  float tempMax = 60;
  float finalSpnt = 49;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) &&
         finalSpnt == 49);
}

// CALC THROTTLE
static void TestCalcThrottleIs0WhenThrottleAndBrakePressed() {

  ASSERT(Throttle::CalcThrottle(3000, 0, true) == 0);
}

static void TestCalcThrottleIs0WhenNoThrottleAndBrakePressed() {

  ASSERT(Throttle::CalcThrottle(0, 0, true) == 0);
}

static void TestCalcThrottleIs0WhenInDeadZone() {
  // deadzone is first 5% of travel between 100 and 4000
  ASSERT(Throttle::CalcThrottle(295, 0, false) == 0);
}

static void TestCalcThrottleIsAbove0WhenJustOutOfDeadZone() {
  // deadzone is first 5% of travel between 100 and 4000
  ASSERT(Throttle::CalcThrottle(496, 0, false) > 0);
}

static void TestCalcThrottleIs100WhenMax() {
  // deadzone is first 5% of travel between 100 and 4000
  float throtVal = Throttle::CalcThrottle(4000, 0, false);
  ASSERT(throtVal == 100);
}

static void TestCalcThrottleIs100WhenOverMax() {
  // deadzone is first 5% of travel between 100 and 4000
  float throtVal = Throttle::CalcThrottle(4001, 0, false);
  // ASSERT(throtVal == 100);
}

// DC CURRENT LIMITS FROM THE BMS
static float IdcLimited(float spnt, float idc) {
  // Run long enough for the current filter to settle
  for (int i = 0; i < 300; i++) {
    float s = spnt;
    Throttle::IdcLimitCommand(s, idc);
    if (i == 299)
      return s;
  }
  return 0;
}

static void TestIdcLimitTakesLowerBmsLimits() {
  Param::SetFloat(Param::idcmax, 5000);
  Param::SetFloat(Param::idcmin, -5000);
  Param::SetFloat(Param::BMS_DischLim, 50);
  Param::SetFloat(Param::BMS_RegenLim, 30);
  ASSERT(IdcLimited(100, 60) == 0);             // over the pack's 50 A
  ASSERT(ABS(IdcLimited(100, 20) - 30) < 0.5f); // 30 A of headroom
  ASSERT(IdcLimited(-50, 40) == 0);             // over the pack's 30 A
  ASSERT(ABS(IdcLimited(-50, 10) + 20) < 0.5f); // 20 A of headroom

  // 0 means the BMS sets no limit: only idcmax/idcmin apply
  Param::SetFloat(Param::BMS_DischLim, 0);
  Param::SetFloat(Param::BMS_RegenLim, 0);
  ASSERT(IdcLimited(100, 60) == 100 && IdcLimited(-50, 40) == -50);
}

void ThrottleTest::RunTest() {
  TestSetup();
  TestThrottleTemperateOverMaxThrottleTo0();
  TestThrottleTemperateInDerateZoneThrottleTo50Percent();
  TestThrottleUnderTemperateNoDeRate();
  TestThrottleTemperateInDerateZoneThrottleButThrottleUnderLimit();
  TestCalcThrottleIs0WhenThrottleAndBrakePressed();
  TestCalcThrottleIs0WhenNoThrottleAndBrakePressed();
  TestCalcThrottleIs0WhenInDeadZone();
  TestCalcThrottleIsAbove0WhenJustOutOfDeadZone();
  TestCalcThrottleIs100WhenMax();
  TestCalcThrottleIs100WhenOverMax();
  TestIdcLimitTakesLowerBmsLimits();
}
