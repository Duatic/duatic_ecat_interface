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

#include "duatic_ecat_interface/internal/soem/foe.hpp"

#include <algorithm>
#include <array>
#include <sstream>

namespace duatic::ecat_interface::internal::soem
{
namespace
{
struct ErrorCodeInfo
{
  uint32_t code;
  std::string_view name;
  std::string_view description;
};

// Codes of the drive's FoE implementation (ETG.1020 and the Duatic drive firmware's ecatfoe.h)
constexpr std::array<ErrorCodeInfo, 15> error_codes{ {
    { 0x8000, "not defined", "the drive gives no reason" },
    { 0x8001, "file not found", "the drive has no file of this name" },
    { 0x8002, "no file access", "the drive does not allow access to this file" },
    { 0x8003, "disk full", "the drive has no room for the file (or the file name is too long)" },
    { 0x8004, "illegal access",
      "the request does not fit the drive's current file access state, e.g. a write request while an earlier transfer "
      "is still open in the drive, or a request that arrived twice" },
    { 0x8005, "invalid packet number",
      "a data packet arrived out of sequence, e.g. a lost, duplicated or reordered frame" },
    { 0x8006, "file already exists", "the file already exists on the drive" },
    { 0x8007, "no user", "the drive does not accept this user (password)" },
    { 0x8008, "bootstrap only", "this file can only be written while the drive is in the Boot state" },
    { 0x8009, "not in bootstrap", "the drive is in Boot and does not know this file name" },
    { 0x800A, "no access rights", "the drive does not permit this access" },
    { 0x800B, "program error", "the drive reports an internal program error" },
    { 0x800C, "wrong checksum", "the drive found a wrong checksum in the file" },
    { 0x800D, "invalid firmware", "the drive rejected the file as invalid firmware" },
    { 0x800F, "no file", "the drive has no file to read" },
} };

}  // namespace

FoeOutcome make_foe_outcome(int wkc, const ec_FOEresultt& result, bool write, std::chrono::microseconds duration)
{
  FoeOutcome outcome;
  outcome.write = write;
  outcome.working_counter = wkc > 0 ? wkc : 0;
  outcome.error_code = result.ErrorCode;
  outcome.error_text = result.ErrorText;
  outcome.packet_number = result.PacketNumber;
  outcome.bytes_transferred = result.Bytes > 0 ? static_cast<std::size_t>(result.Bytes) : 0;
  outcome.duration = duration;
  if (wkc > 0) {
    return outcome;
  }
  switch (-wkc) {
    case EC_ERR_TYPE_FOE_ERROR:
      outcome.failure = FoeFailure::DeviceError;
      break;
    case EC_ERR_TYPE_FOE_FILE_NOTFOUND:
      outcome.failure = FoeFailure::FileNotFound;
      break;
    case EC_ERR_TYPE_FOE_PACKETNUMBER:
      outcome.failure = FoeFailure::PacketNumber;
      break;
    case EC_ERR_TYPE_FOE_BUF2SMALL:
      outcome.failure = FoeFailure::BufferTooSmall;
      break;
    case EC_ERR_TYPE_PACKET_ERROR:
      outcome.failure = FoeFailure::UnexpectedPacket;
      break;
    default:
      // wkc 0 (no answer, or the mailbox took no packet), and anything SOEM may add
      outcome.failure = FoeFailure::Timeout;
      break;
  }
  return outcome;
}

FoeOutcome foe_write(ecx_contextt* context, uint16 slave, const std::string& file_name, std::span<const uint8_t> data)
{
  ec_FOEresultt result{};
  const auto start = std::chrono::steady_clock::now();
  // SOEM's C interface takes non-const pointers, it only reads the name and the data
  const int wkc =
      ecx_FOEwrite_ex(context, slave, const_cast<char*>(file_name.c_str()), 0, static_cast<int>(data.size()),
                      const_cast<uint8_t*>(data.data()), EC_TIMEOUTRXM, &result);
  return make_foe_outcome(
      wkc, result, true,
      std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start));
}

FoeOutcome foe_read(ecx_contextt* context, uint16 slave, const std::string& file_name, std::span<uint8_t> buffer)
{
  ec_FOEresultt result{};
  int size = static_cast<int>(buffer.size());
  const auto start = std::chrono::steady_clock::now();
  const int wkc = ecx_FOEread_ex(context, slave, const_cast<char*>(file_name.c_str()), 0, &size, buffer.data(),
                                 EC_TIMEOUTRXM, &result);
  return make_foe_outcome(
      wkc, result, false,
      std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start));
}

// --- Descriptions ------------------------------------------------------------------------------------------------

std::string_view foe_error_name(uint32_t code)
{
  const auto it = std::ranges::find(error_codes, code, &ErrorCodeInfo::code);
  return it == error_codes.end() ? std::string_view("unknown") : it->name;
}

std::string_view foe_error_description(uint32_t code)
{
  const auto it = std::ranges::find(error_codes, code, &ErrorCodeInfo::code);
  return it == error_codes.end() ? std::string_view("the code is not known") : it->description;
}

namespace
{
std::string where(const FoeOutcome& outcome)
{
  std::ostringstream text;
  text << "in the " << (outcome.write ? "write" : "read") << " after " << outcome.packet_number << " packets, "
       << outcome.bytes_transferred << (outcome.write ? " bytes acknowledged" : " bytes received");
  return text.str();
}
}  // namespace

std::string describe_foe_failure(const FoeOutcome& outcome)
{
  std::ostringstream text;
  switch (outcome.failure) {
    case FoeFailure::None:
      return {};
    case FoeFailure::DeviceError:
    case FoeFailure::FileNotFound:
      text << "FoE error 0x" << std::hex << outcome.error_code << std::dec << " (" << foe_error_name(outcome.error_code)
           << "): " << foe_error_description(outcome.error_code);
      if (!outcome.error_text.empty()) {
        text << "; device text: '" << outcome.error_text << "'";
      }
      break;
    case FoeFailure::Timeout:
      text << "No answer of the drive to the FoE transfer, or its mailbox did not take a packet";
      break;
    case FoeFailure::PacketNumber:
      text << "FoE packet number mismatch";
      break;
    case FoeFailure::UnexpectedPacket:
      text << "A packet that does not belong to the FoE transfer arrived";
      break;
    case FoeFailure::BufferTooSmall:
      text << "The file is larger than the buffer";
      break;
  }
  text << "; " << where(outcome);
  text << "; after " << std::chrono::duration_cast<std::chrono::milliseconds>(outcome.duration).count() << " ms";
  return text.str();
}

MailboxEvent make_foe_failure_event(DeviceId device_id, const FoeOutcome& outcome)
{
  MailboxEvent event{};
  event.timestamp = HighPrecisionClock::now();
  event.device_id = device_id;
  event.protocol = MailboxProtocol::FoE;
  event.severity = MailboxEventSeverity::Error;
  event.code = outcome.error_code;
  event.device_text = outcome.error_text;
  event.description = describe_foe_failure(outcome);
  switch (outcome.failure) {
    case FoeFailure::None:
      event.severity = MailboxEventSeverity::Info;
      event.kind = MailboxEventKind::Unknown;
      break;
    case FoeFailure::DeviceError:
      event.kind = MailboxEventKind::Abort;
      break;
    case FoeFailure::FileNotFound:
      event.kind = MailboxEventKind::NotFound;
      break;
    case FoeFailure::BufferTooSmall:
      event.kind = MailboxEventKind::BufferTooSmall;
      break;
    case FoeFailure::Timeout:
      event.kind = MailboxEventKind::Timeout;
      break;
    case FoeFailure::PacketNumber:
    case FoeFailure::UnexpectedPacket:
      event.kind = MailboxEventKind::ProtocolViolation;
      break;
  }
  return event;
}

}  // namespace duatic::ecat_interface::internal::soem
