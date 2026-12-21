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

#pragma once

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdint>
#include <span>  // NOLINT(build/include_order)
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include "duatic_ecat_interface/types.hpp"

// Mailbox events of the EtherLab backend, built from what the IgH master reports
namespace duatic::ecat_interface::internal::etherlab
{
// SDO abort codes (ETG.1000.6 Table 41)
inline std::string coe_abort_code_to_string(const uint32_t abort_code)
{
  static constexpr std::array<std::pair<uint32_t, std::string_view>, 30> abort_codes{ {
      { 0x05030000, "Toggle bit not changed" },
      { 0x05040000, "SDO protocol timeout" },
      { 0x05040001, "Client/Server command specifier not valid or unknown" },
      { 0x05040005, "Out of memory" },
      { 0x06010000, "Unsupported access to an object" },
      { 0x06010001, "Attempt to read a write only object" },
      { 0x06010002, "Attempt to write a read only object" },
      { 0x06010003, "Subindex cannot be written, SI0 must be 0 for write access" },
      { 0x06010004, "SDO Complete access not supported for objects of variable length" },
      { 0x06010005, "Object length exceeds mailbox size" },
      { 0x06010006, "Object mapped to RxPDO, SDO Download blocked" },
      { 0x06020000, "The object does not exist in the object directory" },
      { 0x06040041, "The object can not be mapped into the PDO" },
      { 0x06040042, "The number and length of the objects to be mapped would exceed the PDO length" },
      { 0x06040043, "General parameter incompatibility reason" },
      { 0x06040047, "General internal incompatibility in the device" },
      { 0x06060000, "Access failed due to a hardware error" },
      { 0x06070010, "Data type does not match, length of service parameter does not match" },
      { 0x06070012, "Data type does not match, length of service parameter too high" },
      { 0x06070013, "Data type does not match, length of service parameter too low" },
      { 0x06090011, "Subindex does not exist" },
      { 0x06090030, "Value range of parameter exceeded (only for write access)" },
      { 0x06090031, "Value of parameter written too high" },
      { 0x06090032, "Value of parameter written too low" },
      { 0x06090036, "Maximum value is less than minimum value" },
      { 0x08000000, "General error" },
      { 0x08000020, "Data cannot be transferred or stored to the application" },
      { 0x08000021, "Data cannot be transferred or stored to the application because of local control" },
      { 0x08000022, "Data cannot be transferred or stored to the application because of the present device state" },
      { 0x08000023, "Object dictionary dynamic generation fails or no object dictionary is present" },
  } };
  const auto it = std::find_if(abort_codes.begin(), abort_codes.end(),
                               [abort_code](const auto& entry) { return entry.first == abort_code; });
  return it != abort_codes.end() ? std::string(it->second) : "Unknown SDO abort code";
}

// FoE error codes reported by a device (ETG.1000.6 Table 92)
inline std::string foe_error_code_to_string(const uint32_t error_code)
{
  static constexpr std::array<std::pair<uint32_t, std::string_view>, 12> error_codes{ {
      { 0x8000, "Not defined" },
      { 0x8001, "Not found" },
      { 0x8002, "Access denied" },
      { 0x8003, "Disk full" },
      { 0x8004, "Illegal" },
      { 0x8005, "Packet number wrong" },
      { 0x8006, "Already exists" },
      { 0x8007, "No user" },
      { 0x8008, "Bootstrap only" },
      { 0x8009, "Not bootstrap" },
      { 0x800A, "No rights" },
      { 0x800B, "Program error" },
  } };
  const auto it = std::find_if(error_codes.begin(), error_codes.end(),
                               [error_code](const auto& entry) { return entry.first == error_code; });
  return it != error_codes.end() ? std::string(it->second) : "Unknown FoE error code";
}

// Result of a FoE request of the IgH master, the values of its ec_foe_error_t
enum class FoeResult : uint32_t
{
  Busy = 0,
  Ready = 1,
  Idle = 2,
  WorkingCounterError = 3,
  ReceiveError = 4,
  ProtocolError = 5,
  NoDataError = 6,
  PacketNumberError = 7,
  OpcodeError = 8,
  TimeoutError = 9,
  SendRxDataError = 10,
  RxDataAckError = 11,
  AckError = 12,
  MailboxFetchError = 13,
  ReadNoDataError = 14,
  MailboxProtocolError = 15
};

// The event of a failed SDO transfer, from the negative errno the master returned and the abort code it received
inline MailboxEvent make_sdo_event(const DeviceId device_id, const SDOIndex index, const SDOSubIndex sub_index,
                                   const int error, const uint32_t abort_code)
{
  MailboxEvent ev{};
  ev.timestamp = HighPrecisionClock::now();
  ev.device_id = device_id;
  ev.protocol = MailboxProtocol::CoE;
  ev.index = index;
  ev.sub_index = sub_index;
  ev.severity = MailboxEventSeverity::Error;

  if (error == -EIO && abort_code != 0) {
    ev.kind = MailboxEventKind::Abort;
    ev.code = abort_code;
    ev.description = coe_abort_code_to_string(abort_code);
    return ev;
  }
  switch (-error) {
    case EIO:
      ev.kind = MailboxEventKind::Timeout;
      ev.description = "No CoE response or a CoE protocol error (no abort code)";
      break;
    case ENOBUFS:
      ev.kind = MailboxEventKind::BufferTooSmall;
      ev.description = "SDO data exceed the buffer";
      break;
    case EPROTONOSUPPORT:
      ev.kind = MailboxEventKind::MailboxLayerError;
      ev.description = "Device does not support CoE";
      break;
    default:
      ev.kind = MailboxEventKind::Unknown;
      ev.description = "SDO transfer failed: " + std::system_category().message(-error);
      break;
  }
  return ev;
}

// The event of a failed FoE transfer, from the negative errno, the master's FoE result and the device's error code
inline MailboxEvent make_foe_event(const DeviceId device_id, const int error, const uint32_t result,
                                   const uint32_t error_code)
{
  MailboxEvent ev{};
  ev.timestamp = HighPrecisionClock::now();
  ev.device_id = device_id;
  ev.protocol = MailboxProtocol::FoE;
  ev.severity = MailboxEventSeverity::Error;

  if (error == -ENOBUFS) {
    ev.kind = MailboxEventKind::BufferTooSmall;
    ev.description = "FoE receive buffer too small";
    return ev;
  }
  const auto foe_result = static_cast<FoeResult>(result);
  switch (foe_result) {
    case FoeResult::OpcodeError:
      ev.kind = error_code == 0x8001 ? MailboxEventKind::NotFound : MailboxEventKind::Abort;
      ev.code = error_code;
      ev.description = "FoE error reported by device: " + foe_error_code_to_string(error_code);
      // device_text stays empty: IgH writes the text of the error packet to the kernel log only
      return ev;
    case FoeResult::WorkingCounterError:
    case FoeResult::TimeoutError:
      ev.kind = MailboxEventKind::Timeout;
      ev.description = "No FoE response";
      break;
    case FoeResult::ReceiveError:
    case FoeResult::ProtocolError:
    case FoeResult::NoDataError:
    case FoeResult::PacketNumberError:
    case FoeResult::SendRxDataError:
    case FoeResult::RxDataAckError:
    case FoeResult::AckError:
    case FoeResult::ReadNoDataError:
      ev.kind = MailboxEventKind::ProtocolViolation;
      ev.description = "FoE protocol error";
      break;
    case FoeResult::MailboxFetchError:
    case FoeResult::MailboxProtocolError:
      ev.kind = MailboxEventKind::MailboxLayerError;
      ev.description = "Mailbox error during FoE transfer";
      break;
    case FoeResult::Busy:
    case FoeResult::Ready:
    case FoeResult::Idle:
    default:
      ev.kind = MailboxEventKind::Unknown;
      ev.description = "FoE transfer failed: " + std::system_category().message(-error);
      return ev;
  }
  ev.description += " (master result " + std::to_string(result) + ")";
  return ev;
}

// Working counter of the last mailbox frame of an FoE transfer, from the negative errno and the master's FoE result:
// 1 if the device answered, 0 if it did not or the request never reached it
constexpr int foe_working_counter(const int error, const uint32_t result)
{
  // -ENOBUFS: the device delivered a file larger than the read buffer
  if (error == 0 || error == -ENOBUFS) {
    return 1;
  }
  if (error != -EIO) {
    return 0;
  }
  switch (static_cast<FoeResult>(result)) {
    case FoeResult::Busy:
    case FoeResult::Ready:
    case FoeResult::Idle:
    case FoeResult::WorkingCounterError:
    case FoeResult::ReceiveError:
    case FoeResult::TimeoutError:
      return 0;
    case FoeResult::ProtocolError:
    case FoeResult::NoDataError:
    case FoeResult::PacketNumberError:
    case FoeResult::OpcodeError:
    case FoeResult::SendRxDataError:
    case FoeResult::RxDataAckError:
    case FoeResult::AckError:
    case FoeResult::MailboxFetchError:
    case FoeResult::ReadNoDataError:
    case FoeResult::MailboxProtocolError:
      return 1;
  }
  return 0;
}

// A CoE emergency as the master stores it: error code (little endian), error register, 5 bytes data
inline MailboxEvent make_emergency_event(const DeviceId device_id, std::span<const uint8_t, 8> message)
{
  EmergencyInfo emcy{};
  emcy.code = static_cast<uint16_t>(message[0] | (message[1] << 8));
  emcy.error_register = message[2];
  emcy.data = { message[3], message[4], message[5], message[6], message[7] };

  MailboxEvent ev{};
  ev.timestamp = HighPrecisionClock::now();
  ev.device_id = device_id;
  ev.protocol = MailboxProtocol::CoE;
  ev.kind = MailboxEventKind::Emergency;
  ev.code = emcy.code;
  ev.severity = emcy.is_reset() ? MailboxEventSeverity::Info : MailboxEventSeverity::Error;
  ev.description = emcy.is_reset() ? "Emergency cleared" : "Device emergency";
  ev.emergency = emcy;
  return ev;
}
}  // namespace duatic::ecat_interface::internal::etherlab
