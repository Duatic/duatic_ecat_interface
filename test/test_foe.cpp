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

#include <algorithm>
#include <cstdint>
#include <deque>
#include <numeric>
#include <string>
#include <vector>

#include "duatic_ecat_interface/internal/soem/foe.hpp"

using namespace duatic::ecat_interface;                  // NOLINT(build/namespaces)
using namespace duatic::ecat_interface::internal::soem;  // NOLINT(build/namespaces)

namespace
{
constexpr std::size_t packet_size = 16;  // data bytes per FoE packet of the scripted mailbox

std::vector<uint8_t> foe_packet(FoeOpcode opcode, uint32_t field, const std::vector<uint8_t>& data = {})
{
  std::vector<uint8_t> packet{ static_cast<uint8_t>(opcode), 0 };
  for (int i = 0; i < 4; ++i) {
    packet.push_back(static_cast<uint8_t>((field >> (8 * i)) & 0xFF));
  }
  packet.insert(packet.end(), data.begin(), data.end());
  return packet;
}

FoeReceived frame(std::vector<uint8_t> packet)
{
  FoeReceived received;
  received.status = FoeReceived::Status::Frame;
  received.working_counter = 1;
  received.is_foe = true;
  received.foe = std::move(packet);
  return received;
}

FoeReceived ack(uint32_t number)
{
  return frame(foe_packet(FoeOpcode::Ack, number));
}

FoeReceived data(uint32_t number, const std::vector<uint8_t>& bytes)
{
  return frame(foe_packet(FoeOpcode::Data, number, bytes));
}

FoeReceived error(uint32_t code, const std::string& text = {})
{
  std::vector<uint8_t> bytes(text.begin(), text.end());
  if (!bytes.empty()) {
    bytes.push_back(0);
  }
  return frame(foe_packet(FoeOpcode::Error, code, bytes));
}

FoeReceived busy()
{
  return frame(foe_packet(FoeOpcode::Busy, 0));
}

FoeReceived nothing()
{
  return FoeReceived{};
}

FoeReceived interrupted()
{
  FoeReceived received;
  received.status = FoeReceived::Status::Interrupted;
  return received;
}

FoeReceived other_protocol()
{
  FoeReceived received;
  received.status = FoeReceived::Status::Frame;
  received.working_counter = 1;
  received.is_foe = false;
  return received;
}

// A drive that answers with what the test scripted, and keeps what the master sent
class ScriptedMailbox final : public FoeMailbox
{
public:
  std::deque<FoeReceived> script;
  std::vector<std::vector<uint8_t>> sent;
  // What the drive's mailbox does with the packets, in order; a packet beyond the script is taken
  std::deque<FoeSendResult> send_script;

  std::size_t max_send_data() const override
  {
    return packet_size;
  }

  std::size_t max_receive_data() const override
  {
    return packet_size;
  }

  void discard_pending() override
  {
  }

  FoeSendResult send(std::span<const uint8_t> packet, std::chrono::microseconds) override
  {
    sent.emplace_back(packet.begin(), packet.end());
    FoeSendResult result;
    result.working_counter = 1;
    if (!send_script.empty()) {
      result = send_script.front();
      send_script.pop_front();
    }
    return result;
  }

  FoeReceived receive(std::chrono::microseconds) override
  {
    if (script.empty()) {
      return nothing();
    }
    auto next = std::move(script.front());
    script.pop_front();
    return next;
  }
};

std::vector<uint8_t> bytes(std::size_t count)
{
  std::vector<uint8_t> result(count);
  std::iota(result.begin(), result.end(), uint8_t{ 1 });
  return result;
}

FoeTimeouts no_pause()
{
  FoeTimeouts timeouts;
  timeouts.busy_pause = std::chrono::microseconds{ 0 };
  return timeouts;
}

uint8_t opcode_of(const std::vector<uint8_t>& packet)
{
  return packet.at(0);
}

uint32_t field_of(const std::vector<uint8_t>& packet)
{
  uint32_t field = 0;
  for (int i = 0; i < 4; ++i) {
    field |= static_cast<uint32_t>(packet.at(static_cast<std::size_t>(2 + i))) << (8 * i);
  }
  return field;
}

std::vector<uint8_t> data_of(const std::vector<uint8_t>& packet)
{
  return { packet.begin() + 6, packet.end() };
}
}  // namespace

// --- write ---

TEST(FoeWrite, SendsTheFileInNumberedPacketsEndingWithAShortOne)
{
  ScriptedMailbox mailbox;
  const auto file = bytes(40);  // 16 + 16 + 8
  mailbox.script = { ack(0), ack(1), ack(2), ack(3) };

  const auto outcome = foe_write(mailbox, "ecat_appl_ti", file);

  ASSERT_TRUE(outcome.ok()) << describe_foe_failure(outcome);
  EXPECT_EQ(outcome.bytes_transferred, 40U);
  EXPECT_EQ(outcome.packet_number, 3U);
  ASSERT_EQ(mailbox.sent.size(), 4U);
  EXPECT_EQ(opcode_of(mailbox.sent[0]), static_cast<uint8_t>(FoeOpcode::Write));
  EXPECT_EQ(data_of(mailbox.sent[0]),
            std::vector<uint8_t>({ 'e', 'c', 'a', 't', '_', 'a', 'p', 'p', 'l', '_', 't', 'i' }));
  for (uint32_t i = 1; i <= 3; ++i) {
    EXPECT_EQ(opcode_of(mailbox.sent[i]), static_cast<uint8_t>(FoeOpcode::Data));
    EXPECT_EQ(field_of(mailbox.sent[i]), i);
  }
  EXPECT_EQ(data_of(mailbox.sent[1]), std::vector<uint8_t>(file.begin(), file.begin() + 16));
  EXPECT_EQ(data_of(mailbox.sent[3]), std::vector<uint8_t>(file.begin() + 32, file.end()));
}

TEST(FoeWrite, AFileEndingOnAFullPacketGetsAnEmptyLastPacket)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(1), ack(2) };

  const auto outcome = foe_write(mailbox, "f", bytes(16));

  ASSERT_TRUE(outcome.ok());
  ASSERT_EQ(mailbox.sent.size(), 3U);
  EXPECT_EQ(data_of(mailbox.sent[1]).size(), 16U);
  EXPECT_TRUE(data_of(mailbox.sent[2]).empty());
  EXPECT_EQ(outcome.bytes_transferred, 16U);
}

TEST(FoeWrite, AnEmptyFileIsOneEmptyPacket)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(1) };

  const auto outcome = foe_write(mailbox, "f", {});

  ASSERT_TRUE(outcome.ok());
  ASSERT_EQ(mailbox.sent.size(), 2U);
  EXPECT_TRUE(data_of(mailbox.sent[1]).empty());
}

TEST(FoeWrite, ABusyAnswerSendsTheLastDataPacketAgain)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), busy(), ack(1), ack(2) };

  const auto outcome = foe_write(mailbox, "f", bytes(20), 0, no_pause());

  ASSERT_TRUE(outcome.ok());
  ASSERT_EQ(mailbox.sent.size(), 4U);  // request, packet 1, packet 1 again, packet 2
  EXPECT_EQ(mailbox.sent[1], mailbox.sent[2]);
  EXPECT_EQ(field_of(mailbox.sent[3]), 2U);
}

TEST(FoeWrite, ABusyAnswerToTheRequestIsWaitedOut)
{
  ScriptedMailbox mailbox;
  mailbox.script = { busy(), ack(0), ack(1) };

  const auto outcome = foe_write(mailbox, "f", bytes(4), 0, no_pause());

  ASSERT_TRUE(outcome.ok());
  EXPECT_EQ(mailbox.sent.size(), 2U);
}

TEST(FoeWrite, AnErrorToTheRequestNamesTheDevicesCodeAndText)
{
  ScriptedMailbox mailbox;
  mailbox.script = { error(0x8004, "busy with another file") };

  const auto outcome = foe_write(mailbox, "ecat_appl_ti", bytes(40));

  EXPECT_EQ(outcome.failure, FoeFailure::DeviceError);
  EXPECT_EQ(outcome.error_code, 0x8004U);
  EXPECT_EQ(outcome.error_text, "busy with another file");
  EXPECT_EQ(outcome.packet_number, 0U);
  EXPECT_EQ(outcome.awaiting_packet, 0U);
  const auto text = describe_foe_failure(outcome);
  EXPECT_NE(text.find("0x8004"), std::string::npos) << text;
  EXPECT_NE(text.find("illegal access"), std::string::npos) << text;
  EXPECT_NE(text.find("busy with another file"), std::string::npos) << text;
  EXPECT_NE(text.find("write request"), std::string::npos) << text;

  const auto event = make_foe_failure_event(1, outcome);
  EXPECT_EQ(event.protocol, MailboxProtocol::FoE);
  EXPECT_EQ(event.kind, MailboxEventKind::Abort);
  EXPECT_EQ(event.code, 0x8004U);
  EXPECT_EQ(event.device_text, "busy with another file");
}

TEST(FoeWrite, AnErrorInTheMiddleSaysHowFarItGot)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(1), ack(2), error(0x8005) };

  const auto outcome = foe_write(mailbox, "f", bytes(100));

  EXPECT_EQ(outcome.failure, FoeFailure::DeviceError);
  EXPECT_EQ(outcome.error_code, 0x8005U);
  EXPECT_EQ(outcome.packet_number, 2U);
  EXPECT_EQ(outcome.bytes_transferred, 32U);
  EXPECT_EQ(outcome.awaiting_packet, 3U);
}

TEST(FoeWrite, FileNotFoundIsItsOwnFailure)
{
  ScriptedMailbox mailbox;
  mailbox.script = { error(0x8001) };

  const auto outcome = foe_write(mailbox, "f", bytes(4));

  EXPECT_EQ(outcome.failure, FoeFailure::FileNotFound);
  EXPECT_EQ(make_foe_failure_event(1, outcome).kind, MailboxEventKind::NotFound);
}

TEST(FoeWrite, AnAcknowledgeWithTheWrongNumberFails)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(5) };

  const auto outcome = foe_write(mailbox, "f", bytes(40));

  EXPECT_EQ(outcome.failure, FoeFailure::PacketNumber);
  EXPECT_EQ(outcome.expected_packet, 1U);
  EXPECT_EQ(outcome.received_packet, 5U);
}

TEST(FoeWrite, APacketThatDoesNotBelongFails)
{
  ScriptedMailbox mailbox;
  mailbox.script = { frame(foe_packet(FoeOpcode::Read, 0)) };
  EXPECT_EQ(foe_write(mailbox, "f", bytes(4)).failure, FoeFailure::UnexpectedPacket);

  ScriptedMailbox other;
  other.script = { other_protocol() };
  const auto outcome = foe_write(other, "f", bytes(4));
  EXPECT_EQ(outcome.failure, FoeFailure::UnexpectedPacket);
  EXPECT_EQ(outcome.opcode, 0);
}

TEST(FoeWrite, NoAnswerIsATimeoutThatSaysWhere)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(1) };  // then nothing

  const auto outcome = foe_write(mailbox, "f", bytes(100));

  EXPECT_EQ(outcome.failure, FoeFailure::Timeout);
  EXPECT_EQ(outcome.packet_number, 1U);
  EXPECT_EQ(outcome.awaiting_packet, 2U);
  EXPECT_EQ(make_foe_failure_event(1, outcome).kind, MailboxEventKind::Timeout);
}

TEST(FoeWrite, AnInterruptionByAnEmergencyDoesNotEndTheTransfer)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), interrupted(), interrupted(), ack(1), ack(2) };

  EXPECT_TRUE(foe_write(mailbox, "f", bytes(20)).ok());
}

TEST(FoeWrite, EndlessInterruptionsAreATimeout)
{
  ScriptedMailbox mailbox;
  mailbox.script.assign(1000, interrupted());

  EXPECT_EQ(foe_write(mailbox, "f", bytes(20)).failure, FoeFailure::Timeout);
}

FoeSendResult send_failure(SendFailure failure, uint16_t status = 0)
{
  FoeSendResult result;
  result.failure = failure;
  result.sm0_status = status;
  return result;
}

TEST(FoeWrite, AMailboxThatDoesNotTakeTheRequestFails)
{
  ScriptedMailbox mailbox;
  mailbox.send_script = { send_failure(SendFailure::NoMailbox) };

  const auto outcome = foe_write(mailbox, "f", bytes(4));

  EXPECT_EQ(outcome.failure, FoeFailure::SendFailed);
  EXPECT_EQ(outcome.send_failure, SendFailure::NoMailbox);
  EXPECT_EQ(mailbox.sent.size(), 1U);
}

TEST(FoeWrite, ASendThatFailsInTheMiddleSaysWhyAndHowFarItGot)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(1), ack(2) };
  mailbox.send_script = { {}, {}, {}, send_failure(SendFailure::NoResponse) };
  for (auto& result : mailbox.send_script) {
    if (result.ok()) {
      result.working_counter = 1;
    }
  }

  const auto outcome = foe_write(mailbox, "f", bytes(100));

  EXPECT_EQ(outcome.failure, FoeFailure::SendFailed);
  EXPECT_EQ(outcome.send_failure, SendFailure::NoResponse);
  EXPECT_EQ(outcome.packet_number, 2U);
  EXPECT_EQ(outcome.awaiting_packet, 3U);
  const auto text = describe_foe_failure(outcome);
  EXPECT_NE(text.find("link down or frames lost"), std::string::npos) << text;
  EXPECT_EQ(make_foe_failure_event(1, outcome).kind, MailboxEventKind::Timeout);
}

TEST(FoeWrite, AFullMailboxIsReportedWithItsStatus)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0) };
  FoeSendResult ok;
  ok.working_counter = 1;
  mailbox.send_script = { ok, send_failure(SendFailure::MailboxFull, 0x0008) };

  const auto outcome = foe_write(mailbox, "f", bytes(100));

  EXPECT_EQ(outcome.send_failure, SendFailure::MailboxFull);
  EXPECT_EQ(outcome.sm0_status, 0x0008U);
  const auto text = describe_foe_failure(outcome);
  EXPECT_NE(text.find("did not read its receive mailbox"), std::string::npos) << text;
  EXPECT_NE(text.find("0x8"), std::string::npos) << text;
}

TEST(FoeWrite, RepeatedWritesAreCounted)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(1), ack(2) };
  FoeSendResult repeated;
  repeated.working_counter = 1;
  repeated.retries = 2;
  FoeSendResult ok;
  ok.working_counter = 1;
  mailbox.send_script = { ok, repeated, repeated };

  const auto outcome = foe_write(mailbox, "f", bytes(20));

  ASSERT_TRUE(outcome.ok());
  EXPECT_EQ(outcome.send_retries, 4U);
}

TEST(FoeWrite, AFailureDescriptionNamesTheRetriesAndTheDuration)
{
  ScriptedMailbox mailbox;
  mailbox.script = { ack(0), ack(1) };
  FoeSendResult ok;
  ok.working_counter = 1;
  FoeSendResult repeated = ok;
  repeated.retries = 3;
  mailbox.send_script = { ok, repeated, send_failure(SendFailure::WriteFailed, 0) };

  const auto outcome = foe_write(mailbox, "f", bytes(100));

  ASSERT_EQ(outcome.send_failure, SendFailure::WriteFailed);
  const auto text = describe_foe_failure(outcome);
  EXPECT_NE(text.find("3 write(s) repeated"), std::string::npos) << text;
  EXPECT_NE(text.find("ms"), std::string::npos) << text;
}

// --- read ---

TEST(FoeRead, AssemblesThePacketsAndAcknowledgesEach)
{
  ScriptedMailbox mailbox;
  const auto file = bytes(40);
  mailbox.script = { data(1, { file.begin(), file.begin() + 16 }), data(2, { file.begin() + 16, file.begin() + 32 }),
                     data(3, { file.begin() + 32, file.end() }) };
  std::vector<uint8_t> buffer(64);

  const auto outcome = foe_read(mailbox, "f", buffer);

  ASSERT_TRUE(outcome.ok()) << describe_foe_failure(outcome);
  EXPECT_EQ(outcome.bytes_transferred, 40U);
  EXPECT_TRUE(std::equal(file.begin(), file.end(), buffer.begin()));
  ASSERT_EQ(mailbox.sent.size(), 4U);  // request and three acknowledges
  EXPECT_EQ(opcode_of(mailbox.sent[0]), static_cast<uint8_t>(FoeOpcode::Read));
  for (uint32_t i = 1; i <= 3; ++i) {
    EXPECT_EQ(opcode_of(mailbox.sent[i]), static_cast<uint8_t>(FoeOpcode::Ack));
    EXPECT_EQ(field_of(mailbox.sent[i]), i);
  }
}

TEST(FoeRead, AnErrorToTheRequestNamesTheDevicesCode)
{
  ScriptedMailbox mailbox;
  mailbox.script = { error(0x800F, "nothing") };
  std::vector<uint8_t> buffer(8);

  const auto outcome = foe_read(mailbox, "f", buffer);

  EXPECT_EQ(outcome.failure, FoeFailure::DeviceError);
  EXPECT_EQ(outcome.error_code, 0x800FU);
  EXPECT_NE(describe_foe_failure(outcome).find("no file"), std::string::npos);
}

TEST(FoeRead, ABufferThatIsTooSmallFails)
{
  ScriptedMailbox mailbox;
  mailbox.script = { data(1, bytes(16)), data(2, bytes(16)) };
  std::vector<uint8_t> buffer(20);

  const auto outcome = foe_read(mailbox, "f", buffer);

  EXPECT_EQ(outcome.failure, FoeFailure::BufferTooSmall);
  EXPECT_EQ(outcome.bytes_transferred, 16U);
}

TEST(FoeRead, ADataPacketOutOfSequenceFails)
{
  ScriptedMailbox mailbox;
  mailbox.script = { data(1, bytes(16)), data(3, bytes(16)) };
  std::vector<uint8_t> buffer(64);

  const auto outcome = foe_read(mailbox, "f", buffer);

  EXPECT_EQ(outcome.failure, FoeFailure::PacketNumber);
  EXPECT_EQ(outcome.expected_packet, 2U);
  EXPECT_EQ(outcome.received_packet, 3U);
}

// --- codes ---

TEST(FoeErrorCodes, TheKnownCodesHaveANameAndADescription)
{
  EXPECT_EQ(foe_error_name(0x8004), "illegal access");
  EXPECT_EQ(foe_error_name(0x8008), "bootstrap only");
  EXPECT_EQ(foe_error_name(0x8009), "not in bootstrap");
  EXPECT_EQ(foe_error_name(0x800D), "invalid firmware");
  EXPECT_EQ(foe_error_name(0x1234), "unknown");
  EXPECT_FALSE(foe_error_description(0x8004).empty());
  EXPECT_FALSE(foe_error_description(0x1234).empty());
}
