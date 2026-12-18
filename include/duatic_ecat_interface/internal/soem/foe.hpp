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

#include <cstddef>
#include <cstdint>

#include <chrono>
#include <span>  // NOLINT(build/include_order)
#include <string>
#include <string_view>

#include "duatic_ecat_interface/internal/soem/soem_context.hpp"
#include "duatic_ecat_interface/types.hpp"

/**
 * @file
 * @brief File over EtherCAT (FoE) transfers for the SOEM backend.
 *
 * The transfer itself is SOEM's ecx_FOEwrite_ex() and ecx_FOEread_ex() (patched in soem_vendor, which also makes them
 * return the drive's error code and text). This file runs them and turns their result into what the backend reports:
 * a FoeOutcome, a description and a mailbox event.
 */
namespace duatic::ecat_interface::internal::soem
{

enum class FoeFailure : uint8_t
{
  None,
  Timeout,           ///< No (usable) answer within the timeout, or the drive's mailbox did not take a packet
  DeviceError,       ///< The drive answered with an FoE error packet: see error_code and error_text
  FileNotFound,      ///< The drive's error packet says file not found (0x8001)
  PacketNumber,      ///< An acknowledge or a data packet with an unexpected number
  UnexpectedPacket,  ///< A packet that does not belong to the transfer
  BufferTooSmall     ///< A read whose file is larger than the buffer
};

/// The result of a transfer
struct FoeOutcome
{
  FoeFailure failure{ FoeFailure::None };
  /// The drive's FoE error code (DeviceError, FileNotFound), e.g. 0x8004
  uint32_t error_code{ 0 };
  /// The text the drive sent with its error packet
  std::string error_text{};
  /// Number of the last packet the drive acknowledged (write) or that was received (read); 0: none
  uint32_t packet_number{ 0 };
  /// Bytes the drive acknowledged (write) or that were received (read)
  std::size_t bytes_transferred{ 0 };
  /// Working counter of the last mailbox frame, 0 if the drive did not answer
  int working_counter{ 0 };
  /// Whether the transfer was a write (for the description)
  bool write{ true };
  /// How long the transfer took
  std::chrono::microseconds duration{ 0 };

  bool ok() const
  {
    return failure == FoeFailure::None;
  }
};

/**
 * @brief The outcome of a SOEM FoE transfer.
 * @param wkc What ecx_FOEwrite_ex() or ecx_FOEread_ex() returned: a working counter > 0 for success, otherwise
 * 0 or a negative EC_ERR_TYPE_*.
 * @param result The transfer's ec_FOEresultt.
 * @param write Whether it was a write.
 * @param duration How long it took.
 */
FoeOutcome make_foe_outcome(int wkc, const ec_FOEresultt& result, bool write, std::chrono::microseconds duration);

/// Writes a file to a drive (password 0). file_name is the file as the drive knows it, e.g. "ecat_appl_ti".
FoeOutcome foe_write(ecx_contextt* context, uint16 slave, const std::string& file_name, std::span<const uint8_t> data);

/// Reads a file from a drive (password 0) into the buffer; FoeOutcome::bytes_transferred is its size afterwards.
FoeOutcome foe_read(ecx_contextt* context, uint16 slave, const std::string& file_name, std::span<uint8_t> buffer);

/// Name of an FoE error code of the drive, e.g. "illegal access" for 0x8004; "unknown" for a code that is not known
std::string_view foe_error_name(uint32_t code);

/// One line on what an FoE error code means for the transfer, e.g. for 0x8004: "the request does not fit the drive's
/// current file access state"
std::string_view foe_error_description(uint32_t code);

/// What went wrong and where, e.g. "FoE error 0x8004 (illegal access): ...; device text: '...'; after 3 packets, ...".
/// Empty for a transfer that succeeded.
std::string describe_foe_failure(const FoeOutcome& outcome);

/// The mailbox event that stands for a failed transfer: protocol FoE, `code` the drive's error code, `description`
/// describe_foe_failure() and `device_text` the drive's text.
MailboxEvent make_foe_failure_event(DeviceId device_id, const FoeOutcome& outcome);

}  // namespace duatic::ecat_interface::internal::soem
