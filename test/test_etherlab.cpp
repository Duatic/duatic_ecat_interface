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

#include <array>
#include <cerrno>
#include <vector>

#include "duatic_ecat_interface/internal/etherlab/bus_state.hpp"
#include "duatic_ecat_interface/internal/etherlab/mailbox.hpp"

// Backend logic of the EtherLab backend that needs neither the IgH master nor its headers
using namespace duatic::ecat_interface;                      // NOLINT(build/namespaces)
using namespace duatic::ecat_interface::internal::etherlab;  // NOLINT(build/namespaces)

TEST(EtherlabState, MapsEveryRequestableStateBothWays)
{
  for (const auto state : { EthercatDeviceState::Init, EthercatDeviceState::PreOp, EthercatDeviceState::Boot,
                            EthercatDeviceState::SafeOp, EthercatDeviceState::Operational }) {
    const auto al_state = to_al_state(state);
    ASSERT_TRUE(al_state.has_value()) << state;
    EXPECT_EQ(from_al_state(*al_state), state);
  }
  EXPECT_FALSE(to_al_state(EthercatDeviceState::None).has_value());
  EXPECT_EQ(from_al_state(0x00), EthercatDeviceState::None);
}

TEST(EtherlabState, ErrorFlagIsNotPartOfTheState)
{
  constexpr uint8_t safeop_with_error = al_state_safeop | al_state_error;
  EXPECT_EQ(from_al_state(safeop_with_error), EthercatDeviceState::SafeOp);
  EXPECT_TRUE(has_error_indication(safeop_with_error));
  EXPECT_FALSE(has_error_indication(al_state_op));
}

TEST(EtherlabState, TransitionTimeoutsFollowTheEsiTimeouts)
{
  EthercatBus::Parameters params;
  EXPECT_EQ(transition_timeout(params, EthercatDeviceState::Init, EthercatDeviceState::PreOp),
            params.timeout_transition_preop);
  EXPECT_EQ(transition_timeout(params, EthercatDeviceState::Operational, EthercatDeviceState::PreOp),
            params.timeout_transition_back_to_init);
  EXPECT_EQ(transition_timeout(params, EthercatDeviceState::Operational, EthercatDeviceState::SafeOp),
            params.timeout_transition_back_to_safeop);
  EXPECT_EQ(transition_timeout(params, EthercatDeviceState::SafeOp, EthercatDeviceState::Operational),
            params.timeout_transition_operational);
  params.timeout_transition_operational = std::chrono::milliseconds{ 0 };
  EXPECT_EQ(transition_timeout(params, EthercatDeviceState::PreOp, EthercatDeviceState::SafeOp),
            std::chrono::milliseconds{ 10000 });
}

TEST(EtherlabCycling, OnlyARecentExchangeOfASpinningBusCounts)
{
  using internal::BusState;
  constexpr std::chrono::nanoseconds timeout = std::chrono::milliseconds{ 100 };
  constexpr int64_t now = 1'000'000'000;
  constexpr int64_t recent = now - 1'000'000;
  constexpr int64_t stale = now - 200'000'000;
  EXPECT_TRUE(is_cycling(BusState::Operational, recent, now, timeout));
  EXPECT_TRUE(is_cycling(BusState::Activated, recent, now, timeout));
  EXPECT_TRUE(is_cycling(BusState::Operational, now - timeout.count(), now, timeout));
  // A stopped or faulted cycle
  EXPECT_FALSE(is_cycling(BusState::Operational, stale, now, timeout));
  // Before the first update_rt()
  EXPECT_FALSE(is_cycling(BusState::Activated, 0, now, timeout));
  // update_rt() does not exchange in the other states, whatever the last exchange
  EXPECT_FALSE(is_cycling(BusState::Configured, recent, now, timeout));
  EXPECT_FALSE(is_cycling(BusState::ShuttingDown, recent, now, timeout));
}

TEST(EtherlabDomain, OnlyACompleteWorkingCounterIsValid)
{
  EXPECT_TRUE(domain_valid(16, WorkingCounterState::Complete));
  EXPECT_FALSE(domain_valid(16, WorkingCounterState::Incomplete));
  EXPECT_FALSE(domain_valid(16, WorkingCounterState::Zero));
  // A domain without data is never exchanged and must not invalidate the cycle
  EXPECT_TRUE(domain_valid(0, WorkingCounterState::Zero));
}

TEST(EtherlabDomain, InputsNeedEveryDeviceOfTheInputDomain)
{
  // A separate input domain (LRD) counts only inputs
  EXPECT_TRUE(inputs_complete(16, WorkingCounterState::Complete, false));
  EXPECT_FALSE(inputs_complete(16, WorkingCounterState::Incomplete, false));
  EXPECT_FALSE(inputs_complete(16, WorkingCounterState::Zero, false));
  // A shared domain (LRW) is incomplete while devices are in SafeOp, only a missing frame is told apart
  EXPECT_TRUE(inputs_complete(16, WorkingCounterState::Incomplete, true));
  EXPECT_FALSE(inputs_complete(16, WorkingCounterState::Zero, true));
  // Without inputs there is nothing to wait for
  EXPECT_TRUE(inputs_complete(0, WorkingCounterState::Zero, false));
  EXPECT_TRUE(inputs_complete(0, WorkingCounterState::Zero, true));
}

TEST(EtherlabSyncManager, ControlRegisterSelectsProcessDataAndDirection)
{
  // Mailbox out (0x26), mailbox in (0x22), outputs (0x64), inputs (0x20)
  EXPECT_FALSE(is_process_data_sync_manager(0x26));
  EXPECT_FALSE(is_process_data_sync_manager(0x22));
  EXPECT_TRUE(is_process_data_sync_manager(0x64));
  EXPECT_TRUE(is_process_data_sync_manager(0x20));
  EXPECT_TRUE(is_output_sync_manager(0x64));
  EXPECT_FALSE(is_output_sync_manager(0x20));
}

TEST(EtherlabPdo, DecodesCoeMappingEntries)
{
  const auto entry = decode_pdo_mapping(0x60410010);
  EXPECT_EQ(entry.index, 0x6041);
  EXPECT_EQ(entry.subindex, 0x00);
  EXPECT_EQ(entry.bit_length, 16);
  const auto gap = decode_pdo_mapping(0x00000008);
  EXPECT_EQ(gap.index, 0x0000);
  EXPECT_EQ(gap.bit_length, 8);
}

TEST(EtherlabPdo, SyncManagerSizeRoundsBitsUpToBytes)
{
  SyncManagerPdos sync_manager{ .index = 2, .output = true };
  EXPECT_EQ(image_size(sync_manager), 0U);
  sync_manager.pdos.push_back(Pdo{ .index = 0x1600, .entries = { { 0x6040, 0, 16 }, { 0x7000, 1, 1 } } });
  EXPECT_EQ(image_size(sync_manager), 3U);
  sync_manager.pdos.push_back(Pdo{ .index = 0x1601, .entries = { { 0x0000, 0, 7 } } });
  EXPECT_EQ(image_size(sync_manager), 3U);
}

TEST(EtherlabSpan, ConsecutiveSyncManagersFormOneSpanPerDirection)
{
  const std::vector<SyncManagerImage> images{ { .output = true, .offset = 10, .size = 4 },
                                              { .output = true, .offset = 14, .size = 2 },
                                              { .output = false, .offset = 16, .size = 8 } };
  const auto rx = device_span(images, true);
  ASSERT_TRUE(rx.has_value());
  EXPECT_EQ(rx->offset, 10U);
  EXPECT_EQ(rx->size, 6U);
  const auto tx = device_span(images, false);
  ASSERT_TRUE(tx.has_value());
  EXPECT_EQ(tx->offset, 16U);
  EXPECT_EQ(tx->size, 8U);
}

TEST(EtherlabSpan, ADirectionWithoutDataIsEmpty)
{
  const std::vector<SyncManagerImage> images{ { .output = false, .offset = 4, .size = 2 },
                                              { .output = true, .offset = 6, .size = 0 } };
  const auto rx = device_span(images, true);
  ASSERT_TRUE(rx.has_value());
  EXPECT_EQ(rx->size, 0U);
}

TEST(EtherlabSpan, AGapBetweenSyncManagersIsRejected)
{
  const std::vector<SyncManagerImage> images{ { .output = false, .offset = 0, .size = 4 },
                                              { .output = false, .offset = 8, .size = 4 } };
  EXPECT_FALSE(device_span(images, false).has_value());
}

TEST(EtherlabReferenceClock, FirstValueIsTheOneClosestToTheEstimate)
{
  ReferenceClockTime clock;
  // Estimate just below a 2^32 boundary, the reference clock just passed it
  constexpr uint64_t estimate = 0x5'FFFF'FF00;
  EXPECT_EQ(clock.update(0x0000'0100, estimate), 0x6'0000'0100U);

  ReferenceClockTime behind;
  constexpr uint64_t later_estimate = 0x6'0000'0100;
  EXPECT_EQ(behind.update(0xFFFF'FF00, later_estimate), 0x5'FFFF'FF00U);
}

TEST(EtherlabReferenceClock, FollowsTheLower32BitAcrossWraps)
{
  ReferenceClockTime clock;
  uint64_t time = clock.update(0xFFFF'F000, 0x1'FFFF'F000);
  EXPECT_EQ(time, 0x1'FFFF'F000U);
  // The estimate is only used for the first value
  time = clock.update(0x0000'1000, 0);
  EXPECT_EQ(time, 0x2'0000'1000U);
  time = clock.update(0x7000'0000, 0);
  EXPECT_EQ(time, 0x2'7000'0000U);
  time = clock.update(0xE000'0000, 0);
  EXPECT_EQ(time, 0x2'E000'0000U);
  time = clock.update(0x0000'0000, 0);
  EXPECT_EQ(time, 0x3'0000'0000U);
}

TEST(EtherlabMailbox, SdoAbortCarriesTheAbortCode)
{
  const auto event = make_sdo_event(3, 0x6060, 0, -EIO, 0x06020000);
  EXPECT_EQ(event.device_id, 3);
  EXPECT_EQ(event.protocol, MailboxProtocol::CoE);
  EXPECT_EQ(event.kind, MailboxEventKind::Abort);
  EXPECT_EQ(event.code, 0x06020000U);
  EXPECT_EQ(event.index, 0x6060);
  EXPECT_EQ(event.sub_index, 0);
  EXPECT_EQ(event.description, "The object does not exist in the object directory");
}

TEST(EtherlabMailbox, SdoFailuresWithoutAbortCode)
{
  EXPECT_EQ(make_sdo_event(1, 0x1000, 0, -EIO, 0).kind, MailboxEventKind::Timeout);
  EXPECT_EQ(make_sdo_event(1, 0x1000, 0, -ENOBUFS, 0).kind, MailboxEventKind::BufferTooSmall);
  EXPECT_EQ(make_sdo_event(1, 0x1000, 0, -EPROTONOSUPPORT, 0).kind, MailboxEventKind::MailboxLayerError);
  EXPECT_EQ(make_sdo_event(1, 0x1000, 0, -EINVAL, 0).kind, MailboxEventKind::Unknown);
  EXPECT_EQ(coe_abort_code_to_string(0x12345678), "Unknown SDO abort code");
}

TEST(EtherlabMailbox, FoeResultsMapToEventKinds)
{
  const auto not_found = make_foe_event(2, -EIO, static_cast<uint32_t>(FoeResult::OpcodeError), 0x8001);
  EXPECT_EQ(not_found.protocol, MailboxProtocol::FoE);
  EXPECT_EQ(not_found.kind, MailboxEventKind::NotFound);
  EXPECT_EQ(not_found.code, 0x8001U);

  const auto denied = make_foe_event(2, -EIO, static_cast<uint32_t>(FoeResult::OpcodeError), 0x8002);
  EXPECT_EQ(denied.kind, MailboxEventKind::Abort);
  EXPECT_EQ(denied.code, 0x8002U);

  EXPECT_EQ(make_foe_event(2, -EIO, static_cast<uint32_t>(FoeResult::TimeoutError), 0).kind, MailboxEventKind::Timeout);
  EXPECT_EQ(make_foe_event(2, -EIO, static_cast<uint32_t>(FoeResult::PacketNumberError), 0).kind,
            MailboxEventKind::ProtocolViolation);
  EXPECT_EQ(make_foe_event(2, -EIO, static_cast<uint32_t>(FoeResult::MailboxFetchError), 0).kind,
            MailboxEventKind::MailboxLayerError);
  EXPECT_EQ(make_foe_event(2, -ENOBUFS, 0, 0).kind, MailboxEventKind::BufferTooSmall);
  EXPECT_EQ(make_foe_event(2, -EINTR, static_cast<uint32_t>(FoeResult::Busy), 0).kind, MailboxEventKind::Unknown);
}

TEST(EtherlabMailbox, FoeWorkingCounterTellsWhetherTheDeviceAnswered)
{
  EXPECT_EQ(foe_working_counter(0, 0), 1);
  // The device sent a file larger than the buffer
  EXPECT_EQ(foe_working_counter(-ENOBUFS, 0), 1);
  // The device answered with an error packet or a broken one
  EXPECT_EQ(foe_working_counter(-EIO, static_cast<uint32_t>(FoeResult::OpcodeError)), 1);
  EXPECT_EQ(foe_working_counter(-EIO, static_cast<uint32_t>(FoeResult::PacketNumberError)), 1);
  EXPECT_EQ(foe_working_counter(-EIO, static_cast<uint32_t>(FoeResult::MailboxProtocolError)), 1);
  // No answer, or the request never reached the device
  EXPECT_EQ(foe_working_counter(-EIO, static_cast<uint32_t>(FoeResult::TimeoutError)), 0);
  EXPECT_EQ(foe_working_counter(-EIO, static_cast<uint32_t>(FoeResult::WorkingCounterError)), 0);
  EXPECT_EQ(foe_working_counter(-EIO, static_cast<uint32_t>(FoeResult::ReceiveError)), 0);
  EXPECT_EQ(foe_working_counter(-EIO, static_cast<uint32_t>(FoeResult::Busy)), 0);
  EXPECT_EQ(foe_working_counter(-EINTR, 0), 0);
}

TEST(EtherlabMailbox, EmergencyIsDecodedFromTheRingRecord)
{
  const std::array<uint8_t, 8> message{ 0x10, 0x82, 0x11, 1, 2, 3, 4, 5 };
  const auto event = make_emergency_event(4, message);
  EXPECT_EQ(event.kind, MailboxEventKind::Emergency);
  EXPECT_EQ(event.severity, MailboxEventSeverity::Error);
  ASSERT_TRUE(event.emergency.has_value());
  EXPECT_EQ(event.emergency->code, 0x8210);
  EXPECT_EQ(event.emergency->error_register, 0x11);
  EXPECT_EQ(event.emergency->data, (std::array<uint8_t, 5>{ 1, 2, 3, 4, 5 }));
  EXPECT_TRUE(event.is_device_fault());

  const std::array<uint8_t, 8> reset{};
  EXPECT_EQ(make_emergency_event(4, reset).severity, MailboxEventSeverity::Info);
  EXPECT_FALSE(make_emergency_event(4, reset).is_device_fault());
}
