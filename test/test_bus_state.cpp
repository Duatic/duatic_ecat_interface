/*
 * Copyright 2026 Duatic AG
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 * disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 * following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 * products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * The EtherCAT Technology, and the trade name "EtherCAT" are the intellectual property of, and protected by Beckhoff
 * Automation GmbH. You may review, edit, compile, link, debug the EtherCAT Master Code, provided that before
 * implementing into a product, using, selling or otherwise distributing an EtherCAT Master License is obtained from
 * Beckhoff Automation GmbH & Co.KG.
 *
 * To receive a copy of the EtherCAT Master License contact Beckhoff Automation GmbH & Co.KG, Huelshorstweg 20,
 * D-33415 Verl, Germany (www.beckhoff.com).
 */
#include <gtest/gtest.h>

#include "duatic_ecat_interface/internal/soem/bus_state.hpp"

using namespace duatic::ecat_interface;                  // NOLINT(build/namespaces)
using namespace duatic::ecat_interface::internal::soem;  // NOLINT(build/namespaces)
using std::chrono::milliseconds;

namespace
{
EthercatBus::Parameters parameters()
{
  EthercatBus::Parameters params;
  params.timeout_transition_operational = milliseconds{ 1 };
  params.timeout_transition_preop = milliseconds{ 2 };
  params.timeout_transition_back_to_init = milliseconds{ 3 };
  params.timeout_transition_back_to_safeop = milliseconds{ 4 };
  return params;
}
}  // namespace

// The mapping of ETG.2000 Device/Info/StateMachine/Timeout
TEST(TransitionTimeout, FollowsTheEsiTimeoutElements)
{
  const auto params = parameters();
  // PreopTimeout: Init -> PreOp/Boot
  EXPECT_EQ(transition_timeout(params, EC_STATE_INIT, EC_STATE_PRE_OP), milliseconds{ 2 });
  EXPECT_EQ(transition_timeout(params, EC_STATE_INIT, EC_STATE_BOOT), milliseconds{ 2 });
  // SafeopOpTimeout: PreOp -> SafeOp and SafeOp -> Op
  EXPECT_EQ(transition_timeout(params, EC_STATE_PRE_OP, EC_STATE_SAFE_OP), milliseconds{ 1 });
  EXPECT_EQ(transition_timeout(params, EC_STATE_SAFE_OP, EC_STATE_OPERATIONAL), milliseconds{ 1 });
  // BackToInitTimeout: any state -> Init and Op/SafeOp -> PreOp
  EXPECT_EQ(transition_timeout(params, EC_STATE_OPERATIONAL, EC_STATE_INIT), milliseconds{ 3 });
  EXPECT_EQ(transition_timeout(params, EC_STATE_BOOT, EC_STATE_INIT), milliseconds{ 3 });
  EXPECT_EQ(transition_timeout(params, EC_STATE_OPERATIONAL, EC_STATE_PRE_OP), milliseconds{ 3 });
  EXPECT_EQ(transition_timeout(params, EC_STATE_SAFE_OP, EC_STATE_PRE_OP), milliseconds{ 3 });
  // BackToSafeopTimeout: Op -> SafeOp
  EXPECT_EQ(transition_timeout(params, EC_STATE_OPERATIONAL, EC_STATE_SAFE_OP), milliseconds{ 4 });
}

TEST(TransitionTimeout, IgnoresTheErrorIndication)
{
  const auto from = static_cast<ec_state>(EC_STATE_SAFE_OP | EC_STATE_ERROR);
  EXPECT_EQ(transition_timeout(parameters(), from, EC_STATE_PRE_OP), milliseconds{ 3 });
}

TEST(TransitionTimeout, DisabledOperationalTimeoutKeepsPreopToSafeopBounded)
{
  auto params = parameters();
  params.timeout_transition_operational = milliseconds{ 0 };
  EXPECT_EQ(transition_timeout(params, EC_STATE_PRE_OP, EC_STATE_SAFE_OP), milliseconds{ 10000 });
}

TEST(Remaining, IsTheTimeLeftUntilTheDeadlineRoundedUp)
{
  const auto now = HighPrecisionClock::now();
  EXPECT_EQ(remaining(now + milliseconds{ 5 }, now), milliseconds{ 5 });
  EXPECT_EQ(remaining(now + std::chrono::microseconds{ 4500 }, now), milliseconds{ 5 });
}

TEST(Remaining, IsZeroOnceTheDeadlinePassed)
{
  const auto now = HighPrecisionClock::now();
  EXPECT_EQ(remaining(now, now), milliseconds{ 0 });
  EXPECT_EQ(remaining(now - milliseconds{ 5 }, now), milliseconds{ 0 });
}

// ETG.2000 Device/Info/StateMachine/Timeout defaults, used as long as no ESI values are configured
TEST(TransitionTimeout, DefaultsAreTheEtg2000Defaults)
{
  const EthercatBus::Parameters params;
  EXPECT_EQ(params.timeout_transition_preop, milliseconds{ 3000 });
  EXPECT_EQ(params.timeout_transition_operational, milliseconds{ 10000 });
  EXPECT_EQ(params.timeout_transition_back_to_init, milliseconds{ 5000 });
  EXPECT_EQ(params.timeout_transition_back_to_safeop, milliseconds{ 200 });
}

TEST(AlControlRequest, AcknowledgesAPendingError)
{
  const auto al_status = static_cast<uint16_t>(EC_STATE_SAFE_OP | EC_STATE_ERROR);
  EXPECT_EQ(al_control_request(EC_STATE_OPERATIONAL, al_status, false), EC_STATE_OPERATIONAL | EC_STATE_ACK);
  EXPECT_EQ(al_control_request(EC_STATE_PRE_OP, al_status, false), EC_STATE_PRE_OP | EC_STATE_ACK);
}

TEST(AlControlRequest, IsThePlainStateWithoutError)
{
  for (const auto state : { EC_STATE_INIT, EC_STATE_PRE_OP, EC_STATE_BOOT, EC_STATE_SAFE_OP, EC_STATE_OPERATIONAL }) {
    EXPECT_EQ(al_control_request(state, EC_STATE_SAFE_OP, false), state);
  }
}

TEST(AlStatus, ErrorIndicationIsTheErrorFlag)
{
  EXPECT_TRUE(has_error_indication(EC_STATE_SAFE_OP | EC_STATE_ERROR));
  EXPECT_FALSE(has_error_indication(EC_STATE_SAFE_OP));
}

TEST(AlStatus, StatusCodeIsIgnoredWithoutErrorFlag)
{
  EXPECT_EQ(valid_al_status_code(EC_STATE_SAFE_OP | EC_STATE_ERROR, 0x001A), 0x001A);
  EXPECT_EQ(valid_al_status_code(EC_STATE_SAFE_OP, 0x001A), 0);
}

TEST(AlControlRequest, NeverAcknowledgesDevicesWithDeviceEmulation)
{
  const auto al_status = static_cast<uint16_t>(EC_STATE_INIT | EC_STATE_ERROR);
  EXPECT_EQ(al_control_request(EC_STATE_PRE_OP, al_status, true), EC_STATE_PRE_OP);
}

TEST(PdiControl, DeviceEmulationIsBit0Of0x0141)
{
  EXPECT_TRUE(has_device_emulation(0x0100));
  EXPECT_FALSE(has_device_emulation(0x00FF));
  EXPECT_FALSE(has_device_emulation(0xFE00));
}

TEST(RefusalWatch, FlagClearBeforeAndSetOnFirstReadIsRefused)
{
  RefusalWatch watch(EC_STATE_PRE_OP, 0);
  EXPECT_TRUE(watch.refused(static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR), 0x0014));
}

TEST(RefusalWatch, StickyFlagWithSameCodeIsNotRefused)
{
  RefusalWatch watch(static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR), 0x0014);
  const auto status = static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR);
  EXPECT_FALSE(watch.refused(status, 0x0014));
  EXPECT_FALSE(watch.refused(status, 0x0014));
}

TEST(RefusalWatch, FlagClearedAndRaisedAgainIsRefused)
{
  RefusalWatch watch(static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR), 0x0014);
  const auto flagged = static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR);
  EXPECT_FALSE(watch.refused(flagged, 0x0014));
  EXPECT_FALSE(watch.refused(EC_STATE_PRE_OP, 0));
  EXPECT_TRUE(watch.refused(flagged, 0x0014));
}

TEST(RefusalWatch, DifferentNonZeroCodeIsRefused)
{
  RefusalWatch watch(static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR), 0x0014);
  EXPECT_TRUE(watch.refused(static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR), 0x001B));
}

TEST(RefusalWatch, FlagNeverSetIsNeverRefused)
{
  RefusalWatch watch(EC_STATE_PRE_OP, 0);
  EXPECT_FALSE(watch.refused(EC_STATE_PRE_OP, 0));
  EXPECT_FALSE(watch.refused(EC_STATE_SAFE_OP, 0));
}

TEST(RefusalWatch, UnknownCodeBeforeWaitsForTheClear)
{
  RefusalWatch watch(static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR), 0);
  const auto flagged = static_cast<uint16_t>(EC_STATE_PRE_OP | EC_STATE_ERROR);
  EXPECT_FALSE(watch.refused(flagged, 0));
  EXPECT_FALSE(watch.refused(flagged, 0x0014));
}

TEST(PdoReceiveTimeout, IsThreeQuartersOfTheCycleTime)
{
  EthercatBus::Parameters params;
  params.dc_cycle_time = std::chrono::milliseconds{ 1 };
  EXPECT_EQ(effective_pdo_receive_timeout(params), std::chrono::microseconds{ 750 });
}

TEST(PdoReceiveTimeout, IsCappedAtTheSoemDefault)
{
  EthercatBus::Parameters params;
  params.dc_cycle_time = std::chrono::milliseconds{ 4 };
  EXPECT_EQ(effective_pdo_receive_timeout(params), std::chrono::microseconds{ 2000 });
}

TEST(PdoReceiveTimeout, KeepsTheSoemDefaultWithoutACycleTime)
{
  EXPECT_EQ(effective_pdo_receive_timeout(EthercatBus::Parameters{}), std::chrono::microseconds{ 2000 });
}

TEST(PdoReceiveTimeout, ConfiguredValueWins)
{
  EthercatBus::Parameters params;
  params.dc_cycle_time = std::chrono::milliseconds{ 1 };
  params.pdo_receive_timeout = std::chrono::microseconds{ 300 };
  EXPECT_EQ(effective_pdo_receive_timeout(params), std::chrono::microseconds{ 300 });
}

namespace
{
// 20 drives with inputs and outputs
ProcessDataCounters counters(const int inputs, const int outputs, const bool separate_inputs = true)
{
  return { .total = inputs + 2 * outputs,
           .expected_total = 60,
           .inputs = inputs,
           .expected_inputs = 20,
           .separate_inputs = separate_inputs };
}

ProcessDataCounters no_frame(const bool separate_inputs = true)
{
  auto result = counters(0, 0, separate_inputs);
  result.total = EC_NOFRAME;
  return result;
}
}  // namespace

TEST(ProcessData, OnlyTheExactWorkingCounterIsComplete)
{
  EXPECT_TRUE(process_data_complete(counters(20, 20)));
  EXPECT_FALSE(process_data_complete(counters(18, 18)));
  EXPECT_FALSE(process_data_complete(counters(20, 21)));
  EXPECT_FALSE(process_data_complete(counters(0, 0)));
  EXPECT_FALSE(process_data_complete(no_frame()));
}

TEST(ProcessData, NothingToCompleteWithoutProcessData)
{
  EXPECT_TRUE(process_data_complete({ EC_NOFRAME, 0, 0, 0, true }));
}

// Two drives without power leave zeros in the frame, a position of 0 rad must not reach anyone, in any bus state
TEST(ProcessData, InputsOfMissingDevicesAreNotUsable)
{
  for (const bool operational : { false, true }) {
    EXPECT_TRUE(inputs_usable(counters(20, 20), operational));
    EXPECT_FALSE(inputs_usable(counters(18, 18), operational));
    EXPECT_FALSE(inputs_usable(no_frame(), operational));
  }
}

// The inputs carry the error of a drive that left Operational
TEST(ProcessData, DevicesInSafeOpDeliverUsableInputs)
{
  EXPECT_TRUE(inputs_usable(counters(20, 19), true));
  EXPECT_TRUE(inputs_usable(counters(20, 0), false));
}

TEST(ProcessData, CommonDatagramsAreCheckedOnceOperational)
{
  EXPECT_TRUE(inputs_usable(counters(20, 0, false), false));
  EXPECT_TRUE(inputs_usable(counters(20, 20, false), true));
  EXPECT_FALSE(inputs_usable(counters(18, 18, false), true));
  EXPECT_FALSE(inputs_usable(no_frame(false), false));
}

TEST(ProcessDataMonitor, FaultAfterTooManyIncompleteCyclesInARow)
{
  ProcessDataMonitor monitor{ 3 };
  for (int i = 0; i < 3; i++) {
    monitor.update(false);
    EXPECT_FALSE(monitor.fault());
  }
  monitor.update(false);
  EXPECT_TRUE(monitor.fault());
  monitor.update(true);
  EXPECT_FALSE(monitor.fault());
}

TEST(ProcessDataMonitor, OccasionalLostFramesAreNoFault)
{
  ProcessDataMonitor monitor{ 3 };
  for (int i = 0; i < 400; i++) {
    monitor.update(i % 4 == 3);
    EXPECT_FALSE(monitor.fault());
  }
}
