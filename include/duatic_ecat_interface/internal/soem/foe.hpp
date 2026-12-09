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
#include <vector>

#include "duatic_ecat_interface/internal/soem/soem_context.hpp"
#include "duatic_ecat_interface/types.hpp"

/**
 * @file
 * @brief File over EtherCAT (FoE) transfers for the SOEM backend: our own versions of SOEM's ecx_FOEwrite() and
 * ecx_FOEread().
 *
 * SOEM's functions only return a number: any error packet of the device becomes -EC_ERR_TYPE_FOE_ERROR and the
 * device's error code and text are lost. These functions run the same transfer (ETG.1020) but report the device's
 * error code and text, where the transfer failed, and what was transferred until then. They talk to the drive through
 * the small FoeMailbox interface, so the whole transfer can be tested without hardware.
 */
namespace duatic::ecat_interface::internal::soem
{

/// FoE opcodes (ETG.1020)
enum class FoeOpcode : uint8_t
{
  Read = 1,
  Write = 2,
  Data = 3,
  Ack = 4,
  Error = 5,
  Busy = 6
};

/// What was received from a mailbox read
struct FoeReceived
{
  enum class Status : uint8_t
  {
    Frame,        ///< A mailbox arrived
    Nothing,      ///< No mailbox within the timeout
    Interrupted,  ///< The read ended early without a frame, e.g. an emergency or a mailbox error was consumed
  };
  Status status{ Status::Nothing };
  int working_counter{ 0 };
  /// True if the mailbox is an FoE mailbox (otherwise `foe` is empty)
  bool is_foe{ false };
  /// The FoE packet: the 6 byte FoE header (opcode, reserved, 32 bit field) followed by the data
  std::vector<uint8_t> foe{};
};

/// Why a mailbox send failed
enum class SendFailure : uint8_t
{
  None,
  NoMailbox,    ///< The drive has no usable mailbox
  NoResponse,   ///< None of the reads of the drive's mailbox status got an answer: link down or frames lost
  MailboxFull,  ///< The drive's receive mailbox stayed full: the drive does not read it
  WriteFailed   ///< The write was not acknowledged, also not after repeating it
};

/// The result of sending a mailbox
struct FoeSendResult
{
  /// Working counter of the write, > 0 if the drive took the packet
  int working_counter{ 0 };
  SendFailure failure{ SendFailure::None };
  /// The last SM0 status that was read (bit 3: mailbox full)
  uint16_t sm0_status{ 0 };
  /// Writes that were not acknowledged and sent again. The repeat carries the same mailbox counter, so a drive that did
  /// get the first one recognises it as a repeat and ignores it (ETG mailbox data link layer).
  std::size_t retries{ 0 };

  bool ok() const
  {
    return failure == SendFailure::None;
  }
};

/// The mailbox of one drive, as far as an FoE transfer needs it
class FoeMailbox
{
public:
  virtual ~FoeMailbox() = default;
  /// Largest data size of an FoE packet the master sends
  virtual std::size_t max_send_data() const = 0;
  /// Largest data size of an FoE packet the drive sends
  virtual std::size_t max_receive_data() const = 0;
  /// Throws away what the drive may still hold in its output mailbox from an earlier access
  virtual void discard_pending() = 0;
  /// Sends an FoE packet (FoE header and data): waits up to the timeout for the drive's mailbox to be empty, then
  /// writes it
  virtual FoeSendResult send(std::span<const uint8_t> foe_packet, std::chrono::microseconds timeout) = 0;
  /// Waits for a mailbox of the drive
  virtual FoeReceived receive(std::chrono::microseconds timeout) = 0;
};

/// SOEM's mailbox functions on one drive's (standard or bootstrap) mailbox, which the context's slave list holds
class SoemFoeMailbox final : public FoeMailbox
{
public:
  SoemFoeMailbox(ecx_contextt* context, uint16 slave);
  std::size_t max_send_data() const override;
  std::size_t max_receive_data() const override;
  void discard_pending() override;
  FoeSendResult send(std::span<const uint8_t> foe_packet, std::chrono::microseconds timeout) override;
  FoeReceived receive(std::chrono::microseconds timeout) override;

private:
  ecx_contextt* context_;
  uint16 slave_;
};

/// Timing of a transfer. The receive timeout is SOEM's (EC_TIMEOUTRXM); a drive gets longer than SOEM's 20 ms to empty
/// its receive mailbox, as it may be busy for a moment.
struct FoeTimeouts
{
  /// Longest wait for the drive's receive mailbox to be empty, per packet
  std::chrono::microseconds send{ 500000 };
  /// Longest wait for an answer, per packet
  std::chrono::microseconds receive{ 700000 };
  /// Pause before a data packet is sent again after the drive answered busy
  std::chrono::microseconds busy_pause{ 1000 };
  /// A drive that stays busy longer than this many answers in a row fails the transfer
  std::size_t max_busy_answers{ 1000 };
};

enum class FoeFailure : uint8_t
{
  None,
  SendFailed,        ///< The drive's mailbox did not take a packet
  Timeout,           ///< No (usable) answer within the timeout
  DeviceError,       ///< The drive answered with an FoE error packet: see error_code and error_text
  FileNotFound,      ///< The drive's error packet says file not found (0x8001)
  PacketNumber,      ///< An acknowledge or a data packet with an unexpected number
  UnexpectedPacket,  ///< A packet that does not belong to the transfer (see opcode)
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
  /// Number of the last packet the drive acknowledged (write) or that was received (read); 0: the request itself
  uint32_t packet_number{ 0 };
  /// The packet whose answer was awaited when the transfer failed (0: the request itself)
  uint32_t awaiting_packet{ 0 };
  /// Bytes the drive acknowledged (write) or that were received (read)
  std::size_t bytes_transferred{ 0 };
  /// Working counter of the last mailbox frame, 0 if the drive did not answer
  int working_counter{ 0 };
  /// PacketNumber: the number that was expected and the one that arrived
  uint32_t expected_packet{ 0 };
  uint32_t received_packet{ 0 };
  /// UnexpectedPacket: the opcode of the packet, 0 if it was no FoE mailbox
  uint8_t opcode{ 0 };
  /// Whether the transfer was a write (for the description)
  bool write{ true };
  /// SendFailed: why, the last mailbox status and how long the send waited
  SendFailure send_failure{ SendFailure::None };
  uint16_t sm0_status{ 0 };
  std::chrono::microseconds send_wait{ 0 };
  /// Writes that were not acknowledged and sent again
  std::size_t send_retries{ 0 };
  /// How long the transfer took
  std::chrono::microseconds duration{ 0 };

  bool ok() const
  {
    return failure == FoeFailure::None;
  }
};

/**
 * @brief Writes a file to a drive: write request, then data packets of at most max_send_data() bytes, numbered from 1,
 * each acknowledged, the last one shorter than a full packet (an empty one if the file is empty or a multiple of the
 * packet size).
 * @param mailbox The drive's mailbox.
 * @param file_name Name of the file as the drive knows it, e.g. "ecat_appl_ti".
 * @param data The file.
 * @param password FoE password, 0 if the drive has none.
 * @param timeouts Timing of the transfer.
 */
FoeOutcome foe_write(FoeMailbox& mailbox, std::string_view file_name, std::span<const uint8_t> data,
                     uint32_t password = 0, const FoeTimeouts& timeouts = {});

/**
 * @brief Reads a file from a drive: read request, then the drive's data packets, each acknowledged, until one is
 * shorter than max_receive_data().
 * @param mailbox The drive's mailbox.
 * @param file_name Name of the file as the drive knows it.
 * @param buffer Where the file goes; FoeOutcome::bytes_transferred is its size afterwards.
 * @param password FoE password, 0 if the drive has none.
 * @param timeouts Timing of the transfer.
 */
FoeOutcome foe_read(FoeMailbox& mailbox, std::string_view file_name, std::span<uint8_t> buffer, uint32_t password = 0,
                    const FoeTimeouts& timeouts = {});

/// Name of an FoE error code of the drive, e.g. "illegal" for 0x8004; "unknown" for a code that is not known
std::string_view foe_error_name(uint32_t code);

/// One line on what an FoE error code means for the transfer, e.g. for 0x8004: "the request does not fit the drive's
/// current file access state"
std::string_view foe_error_description(uint32_t code);

/// What went wrong and where, e.g. "FoE error 0x8004 (illegal): ...; device text: '...'; while the write request was
/// answered". Empty for a transfer that succeeded.
std::string describe_foe_failure(const FoeOutcome& outcome);

/// The mailbox event that stands for a failed transfer: protocol FoE, `code` the drive's error code, `description`
/// describe_foe_failure() and `device_text` the drive's text.
MailboxEvent make_foe_failure_event(DeviceId device_id, const FoeOutcome& outcome);

}  // namespace duatic::ecat_interface::internal::soem
