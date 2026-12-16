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

#include <chrono>
#include <cstring>
#include <string>

#include "duatic_ecat_interface/internal/soem/foe.hpp"

using namespace duatic::ecat_interface;                  // NOLINT(build/namespaces)
using namespace duatic::ecat_interface::internal::soem;  // NOLINT(build/namespaces)

namespace
{
ec_FOEresultt result_of(uint32_t code, const char* text, uint32_t packet, int32_t bytes)
{
  ec_FOEresultt result{};
  result.ErrorCode = code;
  std::strncpy(result.ErrorText, text, EC_FOE_MAXERRORTEXT - 1);
  result.PacketNumber = packet;
  result.Bytes = bytes;
  return result;
}

FoeOutcome failed(int wkc, const ec_FOEresultt& result = {}, bool write = true)
{
  return make_foe_outcome(wkc, result, write, std::chrono::milliseconds(12));
}
}  // namespace

// --- outcome of SOEM's return value ---

TEST(FoeOutcome, APositiveWorkingCounterIsASuccessWithTheTransferredSize)
{
  const auto outcome = make_foe_outcome(1, result_of(0, "", 3, 40), true, std::chrono::milliseconds(5));

  EXPECT_TRUE(outcome.ok());
  EXPECT_EQ(outcome.working_counter, 1);
  EXPECT_EQ(outcome.packet_number, 3U);
  EXPECT_EQ(outcome.bytes_transferred, 40U);
  EXPECT_TRUE(describe_foe_failure(outcome).empty());
}

TEST(FoeOutcome, TheDevicesErrorCodeAndTextAreKept)
{
  const auto outcome = failed(-EC_ERR_TYPE_FOE_ERROR, result_of(0x8004, "file busy", 0, 0));

  EXPECT_EQ(outcome.failure, FoeFailure::DeviceError);
  EXPECT_EQ(outcome.error_code, 0x8004U);
  EXPECT_EQ(outcome.error_text, "file busy");
  EXPECT_EQ(outcome.working_counter, 0);
}

TEST(FoeOutcome, EveryReturnValueOfSoemHasItsFailure)
{
  EXPECT_EQ(failed(-EC_ERR_TYPE_FOE_FILE_NOTFOUND, result_of(0x8001, "", 0, 0)).failure, FoeFailure::FileNotFound);
  EXPECT_EQ(failed(-EC_ERR_TYPE_FOE_PACKETNUMBER).failure, FoeFailure::PacketNumber);
  EXPECT_EQ(failed(-EC_ERR_TYPE_FOE_BUF2SMALL).failure, FoeFailure::BufferTooSmall);
  EXPECT_EQ(failed(-EC_ERR_TYPE_PACKET_ERROR).failure, FoeFailure::UnexpectedPacket);
}

TEST(FoeOutcome, NoAnswerAndUnknownValuesAreATimeout)
{
  EXPECT_EQ(failed(0).failure, FoeFailure::Timeout);
  EXPECT_EQ(failed(-EC_ERR_TYPE_MBX_ERROR).failure, FoeFailure::Timeout);
  EXPECT_EQ(failed(-1234).failure, FoeFailure::Timeout);
}

TEST(FoeOutcome, ANegativeByteCountIsZero)
{
  EXPECT_EQ(failed(0, result_of(0, "", 0, -1)).bytes_transferred, 0U);
}

// --- description ---

TEST(FoeDescription, ADeviceErrorNamesTheCodeTheTextAndHowFarItGot)
{
  const auto text = describe_foe_failure(failed(-EC_ERR_TYPE_FOE_ERROR, result_of(0x8004, "file busy", 2, 32), true));

  EXPECT_NE(text.find("0x8004"), std::string::npos) << text;
  EXPECT_NE(text.find("illegal access"), std::string::npos) << text;
  EXPECT_NE(text.find("device text: 'file busy'"), std::string::npos) << text;
  EXPECT_NE(text.find("write after 2 packets, 32 bytes acknowledged"), std::string::npos) << text;
  EXPECT_NE(text.find("after 12 ms"), std::string::npos) << text;
}

TEST(FoeDescription, AReadCountsBytesReceived)
{
  const auto text = describe_foe_failure(failed(-EC_ERR_TYPE_FOE_BUF2SMALL, result_of(0, "", 1, 16), false));

  EXPECT_NE(text.find("larger than the buffer"), std::string::npos) << text;
  EXPECT_NE(text.find("read after 1 packets, 16 bytes received"), std::string::npos) << text;
}

TEST(FoeDescription, FileNotFoundNamesTheCode)
{
  const auto text = describe_foe_failure(failed(-EC_ERR_TYPE_FOE_FILE_NOTFOUND, result_of(0x8001, "", 0, 0)));

  EXPECT_NE(text.find("file not found"), std::string::npos) << text;
}

TEST(FoeDescription, EachOtherFailureHasItsOwnText)
{
  EXPECT_NE(describe_foe_failure(failed(0)).find("No answer"), std::string::npos);
  EXPECT_NE(describe_foe_failure(failed(-EC_ERR_TYPE_FOE_PACKETNUMBER)).find("packet number"), std::string::npos);
  EXPECT_NE(describe_foe_failure(failed(-EC_ERR_TYPE_PACKET_ERROR)).find("does not belong"), std::string::npos);
}

// --- mailbox event ---

TEST(FoeEvent, TheEventCarriesCodeTextAndDescription)
{
  const auto outcome = failed(-EC_ERR_TYPE_FOE_ERROR, result_of(0x8008, "bootstrap only", 0, 0));
  const auto event = make_foe_failure_event(7, outcome);

  EXPECT_EQ(event.device_id, 7U);
  EXPECT_EQ(event.protocol, MailboxProtocol::FoE);
  EXPECT_EQ(event.severity, MailboxEventSeverity::Error);
  EXPECT_EQ(event.kind, MailboxEventKind::Abort);
  EXPECT_EQ(event.code, 0x8008U);
  EXPECT_EQ(event.device_text, "bootstrap only");
  EXPECT_EQ(event.description, describe_foe_failure(outcome));
}

TEST(FoeEvent, EachFailureHasItsKind)
{
  EXPECT_EQ(make_foe_failure_event(1, failed(-EC_ERR_TYPE_FOE_FILE_NOTFOUND)).kind, MailboxEventKind::NotFound);
  EXPECT_EQ(make_foe_failure_event(1, failed(-EC_ERR_TYPE_FOE_BUF2SMALL)).kind, MailboxEventKind::BufferTooSmall);
  EXPECT_EQ(make_foe_failure_event(1, failed(0)).kind, MailboxEventKind::Timeout);
  EXPECT_EQ(make_foe_failure_event(1, failed(-EC_ERR_TYPE_FOE_PACKETNUMBER)).kind, MailboxEventKind::ProtocolViolation);
  EXPECT_EQ(make_foe_failure_event(1, failed(-EC_ERR_TYPE_PACKET_ERROR)).kind, MailboxEventKind::ProtocolViolation);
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
