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

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>  // NOLINT(build/include_order)
#include <vector>

#include "duatic_ecat_interface/ethercat_bus.hpp"
#include "duatic_ecat_interface/types.hpp"
#include "duatic_ecat_interface/internal/bus_state.hpp"

// Backend logic of the EtherLab backend that does not need the IgH headers
namespace duatic::ecat_interface::internal::etherlab
{
// AL states as the IgH master reports and requests them (ec_al_state_t, plus Boot)
inline constexpr uint8_t al_state_init = 0x01;
inline constexpr uint8_t al_state_preop = 0x02;
inline constexpr uint8_t al_state_boot = 0x03;
inline constexpr uint8_t al_state_safeop = 0x04;
inline constexpr uint8_t al_state_op = 0x08;
// Error Flag of the AL Status (ETG.1000.6 5.3.2), reported by the master next to the state
inline constexpr uint8_t al_state_error = 0x10;

constexpr std::optional<uint8_t> to_al_state(const EthercatDeviceState state)
{
  switch (state) {
    case EthercatDeviceState::Init:
      return al_state_init;
    case EthercatDeviceState::PreOp:
      return al_state_preop;
    case EthercatDeviceState::Boot:
      return al_state_boot;
    case EthercatDeviceState::SafeOp:
      return al_state_safeop;
    case EthercatDeviceState::Operational:
      return al_state_op;
    case EthercatDeviceState::None:
      return std::nullopt;
  }
  return std::nullopt;
}

constexpr EthercatDeviceState from_al_state(const uint8_t al_state)
{
  switch (al_state & 0x0F) {
    case al_state_init:
      return EthercatDeviceState::Init;
    case al_state_preop:
      return EthercatDeviceState::PreOp;
    case al_state_boot:
      return EthercatDeviceState::Boot;
    case al_state_safeop:
      return EthercatDeviceState::SafeOp;
    case al_state_op:
      return EthercatDeviceState::Operational;
    default:
      return EthercatDeviceState::None;
  }
}

constexpr bool has_error_indication(const uint8_t al_state)
{
  return (al_state & al_state_error) != 0;
}

// The timeout of a state transition as defined by the ESI timeout elements (ETG.2000), as for the SOEM backend
inline std::chrono::milliseconds transition_timeout(const EthercatBus::Parameters& params,
                                                    const EthercatDeviceState from, const EthercatDeviceState to)
{
  switch (to) {
    case EthercatDeviceState::PreOp:
      return from == EthercatDeviceState::Init ? params.timeout_transition_preop :
                                                 params.timeout_transition_back_to_init;
    case EthercatDeviceState::Boot:
      return params.timeout_transition_preop;
    case EthercatDeviceState::SafeOp:
      if (from == EthercatDeviceState::Operational) {
        return params.timeout_transition_back_to_safeop;
      }
      // A disabled SafeOp -> Op timeout falls back to the ETG.2000 default of the SafeopOpTimeout
      return params.timeout_transition_operational > std::chrono::milliseconds{ 0 } ?
                 params.timeout_transition_operational :
                 std::chrono::milliseconds{ 10000 };
    case EthercatDeviceState::Operational:
      return params.timeout_transition_operational;
    case EthercatDeviceState::Init:
    case EthercatDeviceState::None:
      return params.timeout_transition_back_to_init;
  }
  return params.timeout_transition_back_to_init;
}

// Time left until a deadline, 0 once it has passed
inline std::chrono::milliseconds remaining(const HighPrecisionClock::time_point deadline,
                                           const HighPrecisionClock::time_point now = HighPrecisionClock::now())
{
  if (deadline <= now) {
    return std::chrono::milliseconds{ 0 };
  }
  return std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
}

// Whether update_rt() exchanges the frames: the bus cycles and its last exchange (0 before the first) is recent
constexpr bool is_cycling(const BusState state, const int64_t last_exchange_ns, const int64_t now_ns,
                          const std::chrono::nanoseconds liveness_timeout)
{
  return (state == BusState::Activated || state == BusState::Operational) && last_exchange_ns != 0 &&
         now_ns - last_exchange_ns <= liveness_timeout.count();
}

// Working counter interpretation of a domain, the values of ec_wc_state_t
enum class WorkingCounterState : uint8_t
{
  Zero = 0,
  Incomplete = 1,
  Complete = 2
};

// A domain is valid if every device exchanged its data, a domain without data is never exchanged
constexpr bool domain_valid(const std::size_t domain_size, const WorkingCounterState state)
{
  return domain_size == 0 || state == WorkingCounterState::Complete;
}

// Every device delivered its inputs. A domain shared with the outputs stays incomplete until every device is
// Operational, there only a returned frame shows
constexpr bool inputs_complete(const std::size_t input_domain_size, const WorkingCounterState state,
                               const bool shared_domain)
{
  if (!shared_domain) {
    return domain_valid(input_domain_size, state);
  }
  return input_domain_size == 0 || state != WorkingCounterState::Zero;
}

// Sync manager control register (ETG.1000.4 Table 58): bits 0-1 operation mode, bit 2 direction
constexpr bool is_process_data_sync_manager(const uint8_t control_register)
{
  // Buffered (3 buffer) mode carries process data, mailbox mode is 0b10
  return (control_register & 0x03) == 0x00;
}

constexpr bool is_output_sync_manager(const uint8_t control_register)
{
  // Written by the EtherCAT side, read by the PDI
  return (control_register & 0x04) != 0;
}

struct PdoEntry
{
  uint16_t index{};
  uint8_t subindex{};
  uint8_t bit_length{};
};

struct Pdo
{
  uint16_t index{};
  std::vector<PdoEntry> entries{};
};

// The PDOs assigned to one process data sync manager of a device
struct SyncManagerPdos
{
  uint8_t index{};
  bool output{ false };
  std::vector<Pdo> pdos{};
};

// A mapping entry of a CoE PDO mapping object (0x1600 / 0x1A00 ff.): index, subindex and bit length
constexpr PdoEntry decode_pdo_mapping(const uint32_t mapping)
{
  return PdoEntry{ .index = static_cast<uint16_t>(mapping >> 16),
                   .subindex = static_cast<uint8_t>((mapping >> 8) & 0xFF),
                   .bit_length = static_cast<uint8_t>(mapping & 0xFF) };
}

// Bytes a sync manager occupies in a domain, its bits rounded up to full bytes as the master does
inline std::size_t image_size(const SyncManagerPdos& sync_manager)
{
  std::size_t bits = 0;
  for (const auto& pdo : sync_manager.pdos) {
    for (const auto& entry : pdo.entries) {
      bits += entry.bit_length;
    }
  }
  return (bits + 7) / 8;
}

// Where the master placed a sync manager in its domain
struct SyncManagerImage
{
  bool output{ false };
  std::size_t offset{ 0 };
  std::size_t size{ 0 };
};

// Byte range of a device's process data in a domain
struct ProcessDataSpan
{
  std::size_t offset{ 0 };
  std::size_t size{ 0 };
};

// The span covering the sync managers of one direction, which follow each other in the domain as for a SOEM device;
// nothing if they do not
inline std::optional<ProcessDataSpan> device_span(std::span<const SyncManagerImage> sync_managers, const bool output)
{
  std::optional<ProcessDataSpan> span{};
  for (const auto& sync_manager : sync_managers) {
    if (sync_manager.output != output || sync_manager.size == 0) {
      continue;
    }
    if (!span) {
      span = ProcessDataSpan{ .offset = sync_manager.offset, .size = sync_manager.size };
      continue;
    }
    if (sync_manager.offset != span->offset + span->size) {
      return std::nullopt;
    }
    span->size += sync_manager.size;
  }
  return span.value_or(ProcessDataSpan{});
}

// Extends the lower 32 bit of the reference clock's DC system time, which the master reports per cycle, to 64 bit
class ReferenceClockTime
{
public:
  /**
   * @param time - lower 32 bit of the reference clock time
   * @param estimate - a 64 bit time less than 2^31 ns away from the reference clock, only used for the first value
   */
  uint64_t update(const uint32_t time, const uint64_t estimate)
  {
    if (!last_) {
      // The value with these lower 32 bit closest to the estimate
      const auto difference = static_cast<int32_t>(time - static_cast<uint32_t>(estimate));
      last_ = estimate + static_cast<uint64_t>(static_cast<int64_t>(difference));
      return *last_;
    }
    const auto delta = static_cast<int32_t>(time - static_cast<uint32_t>(*last_));
    *last_ += static_cast<uint64_t>(static_cast<int64_t>(delta));
    return *last_;
  }

  void reset()
  {
    last_.reset();
  }

private:
  std::optional<uint64_t> last_{};
};
}  // namespace duatic::ecat_interface::internal::etherlab
