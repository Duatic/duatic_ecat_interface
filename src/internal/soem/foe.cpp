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
#include <cstring>
#include <sstream>
#include <thread>

namespace duatic::ecat_interface::internal::soem
{
namespace
{
constexpr std::size_t foe_header_size = 6;  // opcode, reserved, 32 bit field
constexpr std::size_t mailbox_header_size = sizeof(ec_mbxheadert);
// Room in the mailbox for the FoE header, next to the mailbox header
constexpr std::size_t mailbox_overhead = mailbox_header_size + foe_header_size;
constexpr uint32_t error_file_not_found = 0x8001;
// SM0 status bit 3: the drive's receive mailbox is full
constexpr uint16_t mailbox_full_bit = 0x08;
// Pause between two reads of the mailbox status [us], as in SOEM
constexpr std::chrono::microseconds status_poll_pause{ 200 };
// A write that was not acknowledged is repeated, with the same mailbox counter, up to this many times in all
constexpr std::size_t max_write_attempts = 3;
// A read that returns without a frame this many times in a row (emergencies, mailbox errors that were consumed
// meanwhile) is a timeout
constexpr std::size_t max_interruptions = 100;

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

std::vector<uint8_t> make_packet(FoeOpcode opcode, uint32_t field, std::span<const uint8_t> data = {})
{
  std::vector<uint8_t> packet(foe_header_size);
  packet[0] = static_cast<uint8_t>(opcode);
  packet[1] = 0;
  for (std::size_t i = 0; i < 4; ++i) {
    packet[2 + i] = static_cast<uint8_t>((field >> (8 * i)) & 0xFF);
  }
  packet.insert(packet.end(), data.begin(), data.end());
  return packet;
}

std::span<const uint8_t> as_bytes(std::string_view text)
{
  return { reinterpret_cast<const uint8_t*>(text.data()), text.size() };
}

// A received FoE packet, split into its parts
struct Packet
{
  uint8_t opcode{ 0 };
  uint32_t field{ 0 };
  std::span<const uint8_t> data{};
};

// Waits for an FoE packet. Returns false with the failure set if none arrives or something else does.
bool receive_packet(FoeMailbox& mailbox, const FoeTimeouts& timeouts, FoeOutcome& outcome,
                    std::vector<uint8_t>& storage, Packet& packet)
{
  for (std::size_t interruptions = 0;; ++interruptions) {
    auto received = mailbox.receive(timeouts.receive);
    outcome.working_counter = received.working_counter;
    if (received.status == FoeReceived::Status::Interrupted && interruptions < max_interruptions) {
      continue;
    }
    if (received.status != FoeReceived::Status::Frame) {
      outcome.failure = FoeFailure::Timeout;
      return false;
    }
    if (!received.is_foe || received.foe.size() < foe_header_size) {
      outcome.failure = FoeFailure::UnexpectedPacket;
      outcome.opcode = 0;
      return false;
    }
    storage = std::move(received.foe);
    packet.opcode = storage[0];
    packet.field = 0;
    for (std::size_t i = 0; i < 4; ++i) {
      packet.field |= static_cast<uint32_t>(storage[2 + i]) << (8 * i);
    }
    packet.data = std::span<const uint8_t>(storage).subspan(foe_header_size);
    return true;
  }
}

// The packet is an error packet: records the code and the text
void set_device_error(const Packet& packet, FoeOutcome& outcome)
{
  outcome.error_code = packet.field;
  const auto end = std::find(packet.data.begin(), packet.data.end(), uint8_t{ 0 });
  outcome.error_text.assign(packet.data.begin(), end);
  outcome.failure = packet.field == error_file_not_found ? FoeFailure::FileNotFound : FoeFailure::DeviceError;
}

bool send_packet(FoeMailbox& mailbox, const FoeTimeouts& timeouts, const std::vector<uint8_t>& packet,
                 FoeOutcome& outcome)
{
  const auto sent = mailbox.send(packet, timeouts.send);
  outcome.working_counter = sent.working_counter;
  outcome.send_retries += sent.retries;
  if (!sent.ok()) {
    outcome.failure = FoeFailure::SendFailed;
    outcome.send_failure = sent.failure;
    outcome.sm0_status = sent.sm0_status;
    outcome.send_wait = timeouts.send;
    return false;
  }
  return true;
}
}  // namespace

// --- SOEM mailbox ------------------------------------------------------------------------------------------------

SoemFoeMailbox::SoemFoeMailbox(ecx_contextt* context, uint16 slave) : context_(context), slave_(slave)
{
}

std::size_t SoemFoeMailbox::max_send_data() const
{
  const std::size_t size = context_->slavelist[slave_].mbx_l;
  return size > mailbox_overhead ? size - mailbox_overhead : 0;
}

std::size_t SoemFoeMailbox::max_receive_data() const
{
  const std::size_t size = context_->slavelist[slave_].mbx_rl;
  return size > mailbox_overhead ? size - mailbox_overhead : 0;
}

void SoemFoeMailbox::discard_pending()
{
  ec_mbxbuft in;
  ec_clearmbx(&in);
  // A timeout of 0 reads the mailbox once
  ecx_mbxreceive(context_, slave_, &in, 0);
}

FoeSendResult SoemFoeMailbox::send(std::span<const uint8_t> foe_packet, std::chrono::microseconds timeout)
{
  FoeSendResult result;
  auto& slave = context_->slavelist[slave_];
  const std::size_t mailbox_size = slave.mbx_l;
  if (mailbox_size == 0 || mailbox_size > EC_MAXMBX || foe_packet.size() + mailbox_header_size > mailbox_size) {
    result.failure = SendFailure::NoMailbox;
    return result;
  }

  // The mailbox is written as a whole; the rest of it is zero
  ec_mbxbuft out;
  ec_clearmbx(&out);
  auto* header = reinterpret_cast<ec_mbxheadert*>(&out);
  header->length = htoes(static_cast<uint16>(foe_packet.size()));
  header->address = htoes(0x0000);
  header->priority = 0x00;
  // The mailbox counter is the session handle of the mailbox protocol
  const uint8 count = ec_nextmbxcnt(slave.mbx_cnt);
  slave.mbx_cnt = count;
  header->mbxtype = static_cast<uint8>(ECT_MBXT_FOE + (count << 4));
  std::memcpy(&out[mailbox_header_size], foe_packet.data(), foe_packet.size());

  // Reads the mailbox status; false if the drive did not answer
  const auto read_status = [&]() {
    uint8 status = 0;
    const int wkc = ecx_FPRD(context_->port, slave.configadr, ECT_REG_SM0STAT, sizeof(status), &status, EC_TIMEOUTRET);
    if (wkc <= 0) {
      return false;
    }
    result.sm0_status = status;
    return true;
  };

  // Wait for the drive's mailbox to be empty, like SOEM does (ecx_mbxempty)
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  bool answered = false;
  for (bool empty = false; !empty;) {
    if (read_status()) {
      answered = true;
      empty = (result.sm0_status & mailbox_full_bit) == 0;
    }
    if (!empty) {
      if (std::chrono::steady_clock::now() >= deadline) {
        result.failure = answered ? SendFailure::MailboxFull : SendFailure::NoResponse;
        return result;
      }
      std::this_thread::sleep_for(status_poll_pause);
    }
  }

  // Write it. A write that is not acknowledged may still have arrived (only the answer was lost), so it is sent again
  // unchanged, with the same mailbox counter: a drive that already has it recognises the repeat and ignores it
  for (std::size_t attempt = 0; attempt < max_write_attempts; ++attempt) {
    result.working_counter = ecx_FPWR(context_->port, slave.configadr, slave.mbx_wo, static_cast<uint16>(mailbox_size),
                                      &out, EC_TIMEOUTRET3);
    if (result.working_counter > 0) {
      return result;
    }
    ++result.retries;
  }
  result.failure = SendFailure::WriteFailed;
  return result;
}

FoeReceived SoemFoeMailbox::receive(std::chrono::microseconds timeout)
{
  ec_mbxbuft in;
  ec_clearmbx(&in);
  const auto start = std::chrono::steady_clock::now();
  FoeReceived received;
  received.working_counter = ecx_mbxreceive(context_, slave_, &in, static_cast<int>(timeout.count()));
  if (received.working_counter <= 0) {
    // SOEM consumes an emergency or a mailbox error and returns at once, a drive that does not answer takes the timeout
    const auto elapsed = std::chrono::steady_clock::now() - start;
    received.status = elapsed < timeout * 9 / 10 ? FoeReceived::Status::Interrupted : FoeReceived::Status::Nothing;
    return received;
  }
  received.status = FoeReceived::Status::Frame;
  const auto* header = reinterpret_cast<const ec_mbxheadert*>(&in);
  received.is_foe = (header->mbxtype & 0x0f) == ECT_MBXT_FOE;
  if (received.is_foe) {
    const std::size_t length = std::min<std::size_t>(etohs(header->length), EC_MAXMBX - mailbox_header_size);
    received.foe.assign(&in[mailbox_header_size], &in[mailbox_header_size] + length);
  }
  return received;
}

// --- Transfers ------------------------------------------------------------------------------------------------

namespace
{
FoeOutcome write_file(FoeMailbox& mailbox, std::string_view file_name, std::span<const uint8_t> data, uint32_t password,
                      const FoeTimeouts& timeouts)
{
  FoeOutcome outcome;
  outcome.write = true;
  const std::size_t max_data = mailbox.max_send_data();
  if (max_data == 0) {
    outcome.failure = FoeFailure::SendFailed;
    return outcome;
  }
  mailbox.discard_pending();

  if (!send_packet(
          mailbox, timeouts,
          make_packet(FoeOpcode::Write, password, as_bytes(file_name).first(std::min(file_name.size(), max_data))),
          outcome)) {
    return outcome;
  }

  uint32_t sent_packet = 0;  // number of the last data packet sent, 0: none yet
  std::size_t offset = 0;    // bytes sent
  std::size_t last_offset = 0;
  bool last_packet_sent = false;
  std::size_t busy_answers = 0;
  std::vector<uint8_t> storage;

  for (;;) {
    outcome.awaiting_packet = sent_packet;
    Packet packet;
    if (!receive_packet(mailbox, timeouts, outcome, storage, packet)) {
      return outcome;
    }

    switch (static_cast<FoeOpcode>(packet.opcode)) {
      case FoeOpcode::Ack:
      {
        if (packet.field != sent_packet) {
          outcome.failure = FoeFailure::PacketNumber;
          outcome.expected_packet = sent_packet;
          outcome.received_packet = packet.field;
          return outcome;
        }
        busy_answers = 0;
        outcome.packet_number = sent_packet;
        outcome.bytes_transferred = offset;
        if (last_packet_sent) {
          return outcome;
        }
        // The next packet; a packet shorter than a full one ends the file, so a file that ends on a full packet gets an
        // empty one
        const std::size_t size = std::min(max_data, data.size() - offset);
        last_packet_sent = size < max_data;
        last_offset = offset;
        ++sent_packet;
        offset += size;
        if (!send_packet(mailbox, timeouts, make_packet(FoeOpcode::Data, sent_packet, data.subspan(last_offset, size)),
                         outcome)) {
          outcome.awaiting_packet = sent_packet;
          return outcome;
        }
        break;
      }
      case FoeOpcode::Busy:
      {
        // Before the first data packet there is nothing to send again, the answer to the request is still to come
        if (sent_packet == 0) {
          break;
        }
        if (++busy_answers > timeouts.max_busy_answers) {
          outcome.failure = FoeFailure::Timeout;
          return outcome;
        }
        std::this_thread::sleep_for(timeouts.busy_pause);
        const std::size_t size = offset - last_offset;
        if (!send_packet(mailbox, timeouts, make_packet(FoeOpcode::Data, sent_packet, data.subspan(last_offset, size)),
                         outcome)) {
          return outcome;
        }
        break;
      }
      case FoeOpcode::Error:
        set_device_error(packet, outcome);
        return outcome;
      case FoeOpcode::Read:
      case FoeOpcode::Write:
      case FoeOpcode::Data:
      default:
        outcome.failure = FoeFailure::UnexpectedPacket;
        outcome.opcode = packet.opcode;
        return outcome;
    }
  }
}

FoeOutcome read_file(FoeMailbox& mailbox, std::string_view file_name, std::span<uint8_t> buffer, uint32_t password,
                     const FoeTimeouts& timeouts)
{
  FoeOutcome outcome;
  outcome.write = false;
  const std::size_t max_data = mailbox.max_receive_data();
  if (max_data == 0 || mailbox.max_send_data() == 0) {
    outcome.failure = FoeFailure::SendFailed;
    return outcome;
  }
  mailbox.discard_pending();

  if (!send_packet(mailbox, timeouts,
                   make_packet(FoeOpcode::Read, password,
                               as_bytes(file_name).first(std::min(file_name.size(), mailbox.max_send_data()))),
                   outcome)) {
    return outcome;
  }

  uint32_t expected_packet = 1;
  std::vector<uint8_t> storage;
  for (;;) {
    outcome.awaiting_packet = expected_packet;
    Packet packet;
    if (!receive_packet(mailbox, timeouts, outcome, storage, packet)) {
      return outcome;
    }
    switch (static_cast<FoeOpcode>(packet.opcode)) {
      case FoeOpcode::Data:
      {
        if (packet.field != expected_packet) {
          outcome.failure = FoeFailure::PacketNumber;
          outcome.expected_packet = expected_packet;
          outcome.received_packet = packet.field;
          return outcome;
        }
        if (outcome.bytes_transferred + packet.data.size() > buffer.size()) {
          outcome.failure = FoeFailure::BufferTooSmall;
          return outcome;
        }
        std::copy(packet.data.begin(), packet.data.end(),
                  buffer.begin() + static_cast<std::ptrdiff_t>(outcome.bytes_transferred));
        outcome.bytes_transferred += packet.data.size();
        outcome.packet_number = expected_packet;
        if (!send_packet(mailbox, timeouts, make_packet(FoeOpcode::Ack, expected_packet), outcome)) {
          return outcome;
        }
        // A packet shorter than a full one is the last
        if (packet.data.size() < max_data) {
          return outcome;
        }
        ++expected_packet;
        break;
      }
      case FoeOpcode::Error:
        set_device_error(packet, outcome);
        return outcome;
      case FoeOpcode::Read:
      case FoeOpcode::Write:
      case FoeOpcode::Ack:
      case FoeOpcode::Busy:
      default:
        outcome.failure = FoeFailure::UnexpectedPacket;
        outcome.opcode = packet.opcode;
        return outcome;
    }
  }
}

}  // namespace

FoeOutcome foe_write(FoeMailbox& mailbox, std::string_view file_name, std::span<const uint8_t> data, uint32_t password,
                     const FoeTimeouts& timeouts)
{
  const auto start = std::chrono::steady_clock::now();
  auto outcome = write_file(mailbox, file_name, data, password, timeouts);
  outcome.duration = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start);
  return outcome;
}

FoeOutcome foe_read(FoeMailbox& mailbox, std::string_view file_name, std::span<uint8_t> buffer, uint32_t password,
                    const FoeTimeouts& timeouts)
{
  const auto start = std::chrono::steady_clock::now();
  auto outcome = read_file(mailbox, file_name, buffer, password, timeouts);
  outcome.duration = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start);
  return outcome;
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
  const char* what = outcome.write ? "write" : "read";
  if (outcome.awaiting_packet == 0) {
    text << "while the " << what << " request was answered";
  } else if (outcome.write) {
    text << "while the answer to data packet " << outcome.awaiting_packet << " was awaited (" << outcome.packet_number
         << " packets, " << outcome.bytes_transferred << " bytes acknowledged)";
  } else {
    text << "while data packet " << outcome.awaiting_packet << " was awaited (" << outcome.bytes_transferred
         << " bytes received)";
  }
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
    case FoeFailure::SendFailed:
      switch (outcome.send_failure) {
        case SendFailure::NoResponse:
          text << "No answer of the drive to the reads of its mailbox status for "
               << std::chrono::duration_cast<std::chrono::milliseconds>(outcome.send_wait).count()
               << " ms (link down or frames lost)";
          break;
        case SendFailure::MailboxFull:
          text << "The drive did not read its receive mailbox for "
               << std::chrono::duration_cast<std::chrono::milliseconds>(outcome.send_wait).count()
               << " ms (mailbox status 0x" << std::hex << outcome.sm0_status << std::dec << ")";
          break;
        case SendFailure::WriteFailed:
          text << "The mailbox write was not acknowledged, also not after repeating it (mailbox status 0x" << std::hex
               << outcome.sm0_status << std::dec << ")";
          break;
        case SendFailure::NoMailbox:
          text << "The drive has no usable mailbox";
          break;
        case SendFailure::None:
          text << "The drive's mailbox did not take the FoE packet";
          break;
      }
      break;
    case FoeFailure::Timeout:
      text << "No answer of the drive to the FoE transfer";
      break;
    case FoeFailure::PacketNumber:
      text << "FoE packet number mismatch: expected " << outcome.expected_packet << ", received "
           << outcome.received_packet;
      break;
    case FoeFailure::UnexpectedPacket:
      if (outcome.opcode == 0) {
        text << "A mailbox that is no FoE packet arrived during the FoE transfer";
      } else {
        text << "Unexpected FoE packet (opcode " << static_cast<int>(outcome.opcode) << ")";
      }
      break;
    case FoeFailure::BufferTooSmall:
      text << "The file is larger than the buffer";
      break;
  }
  text << "; " << where(outcome);
  if (outcome.send_retries > 0) {
    text << "; " << outcome.send_retries << " write(s) repeated";
  }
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
    case FoeFailure::SendFailed:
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
