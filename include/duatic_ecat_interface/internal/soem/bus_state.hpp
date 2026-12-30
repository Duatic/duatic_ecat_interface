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

#include "duatic_ecat_interface/ethercat_bus.hpp"

#include <soem_vendor/ethercat.h>  // NOLINT(build/include_order)

#include <atomic>   // NOLINT(build/include_order)
#include <chrono>   // NOLINT(build/include_order)
#include <cstddef>  // NOLINT(build/include_order)
#include <cstdint>  // NOLINT(build/include_order)

namespace duatic::ecat_interface::internal::soem
{

enum class BusState
{
  PreInit,
  Initialized,
  Configured,
  Activated,
  Operational,
  ShuttingDown,
  Shutdown
};

inline std::ostream& operator<<(std::ostream& os, BusState state)
{
  switch (state) {
    case BusState::PreInit:
      return os << "PreInit";
    case BusState::Initialized:
      return os << "Initialized";
    case BusState::Configured:
      return os << "Configured";
    case BusState::Activated:
      return os << "Activated";
    case BusState::Operational:
      return os << "Operational";
    case BusState::ShuttingDown:
      return os << "ShuttingDown";
    case BusState::Shutdown:
      return os << "Shutdown";
  }

  return os << "Unknown";
}

static constexpr ec_state map_to_soem_device_state(const EthercatDeviceState state)
{
  switch (state) {
    case EthercatDeviceState::None:
      return ec_state::EC_STATE_NONE;
    case EthercatDeviceState::Init:
      return ec_state::EC_STATE_INIT;
    case EthercatDeviceState::PreOp:
      return ec_state::EC_STATE_PRE_OP;
    case EthercatDeviceState::Boot:
      return ec_state::EC_STATE_BOOT;
    case EthercatDeviceState::SafeOp:
      return ec_state::EC_STATE_SAFE_OP;
    case EthercatDeviceState::Operational:
      return ec_state::EC_STATE_OPERATIONAL;

    default:
      return ec_state::EC_STATE_NONE;
  }
}

static constexpr EthercatDeviceState map_from_soem_device_state(const ec_state state)
{
  switch (state) {
    case ec_state::EC_STATE_NONE:
      return EthercatDeviceState::None;
    case ec_state::EC_STATE_INIT:
      return EthercatDeviceState::Init;
    case ec_state::EC_STATE_PRE_OP:
      return EthercatDeviceState::PreOp;
    case ec_state::EC_STATE_BOOT:
      return EthercatDeviceState::Boot;
    case ec_state::EC_STATE_SAFE_OP:
      return EthercatDeviceState::SafeOp;
    case ec_state::EC_STATE_OPERATIONAL:
      return EthercatDeviceState::Operational;
    case ec_state::EC_STATE_ACK:
      // This state is just an additional status bit
      return EthercatDeviceState::None;
    default:
      return EthercatDeviceState::None;
  }
}

// The timeout of a state transition as defined by the ESI timeout elements (ETG.2000)
inline std::chrono::milliseconds transition_timeout(const EthercatBus::Parameters& params, const ec_state from,
                                                    const ec_state to)
{
  const auto current = static_cast<ec_state>(from & 0x0F);
  switch (to & 0x0F) {
    case ec_state::EC_STATE_PRE_OP:
      return current == ec_state::EC_STATE_INIT ? params.timeout_transition_preop :
                                                  params.timeout_transition_back_to_init;
    case ec_state::EC_STATE_BOOT:
      return params.timeout_transition_preop;
    case ec_state::EC_STATE_SAFE_OP:
      if (current == ec_state::EC_STATE_OPERATIONAL) {
        return params.timeout_transition_back_to_safeop;
      }
      // A disabled SafeOp -> Op timeout falls back to the ETG.2000 default of the SafeopOpTimeout
      return params.timeout_transition_operational > std::chrono::milliseconds{ 0 } ?
                 params.timeout_transition_operational :
                 std::chrono::milliseconds{ 10000 };
    case ec_state::EC_STATE_OPERATIONAL:
      return params.timeout_transition_operational;
    default:
      return params.timeout_transition_back_to_init;
  }
}

// How long one cycle waits for its process data frames: the configured value, otherwise 3/4 of the cycle time but at
// most EC_TIMEOUTRET (the SOEM default, also used without a cycle time) - a lost frame then does not overrun the cycle
inline std::chrono::microseconds effective_pdo_receive_timeout(const EthercatBus::Parameters& params)
{
  using std::chrono::microseconds;
  if (params.pdo_receive_timeout) {
    return *params.pdo_receive_timeout;
  }
  const microseconds default_timeout{ EC_TIMEOUTRET };
  if (params.dc_cycle_time <= std::chrono::nanoseconds{ 0 }) {
    return default_timeout;
  }
  const auto derived = std::chrono::duration_cast<microseconds>(params.dc_cycle_time * 3 / 4);
  return std::clamp(derived, microseconds{ 1 }, default_timeout);
}

// The Error Flag of an AL Status (ETG.1000.6 5.3.2)
constexpr bool has_error_indication(const uint16_t al_status)
{
  return (al_status & EC_STATE_ERROR) != 0;
}

// Decides from successive AL Status reads whether a state request was refused. The Error Flag is sticky until it is
// acknowledged. Constructed with the AL Status (flag and code) seen right BEFORE the request: a flag that was
// already set then says nothing; a flag that was clear before the request and is set afterwards, or a flag that was
// seen cleared and rose again, is a refusal (ETG.1000.6 5.3.2 / Table 10, 103).
class RefusalWatch
{
public:
  RefusalWatch(const uint16_t al_status_before, const uint16_t al_status_code_before)
    : seen_clear_(!has_error_indication(al_status_before)), code_before_(al_status_code_before)
  {
  }

  bool refused(const uint16_t al_status, const uint16_t al_status_code)
  {
    if (!has_error_indication(al_status)) {
      seen_clear_ = true;
      return false;
    }
    if (seen_clear_) {
      return true;
    }
    // flag set before the request and not seen cleared since: only a different non-zero code is a new refusal
    return code_before_ != 0 && al_status_code != 0 && al_status_code != code_before_;
  }

private:
  bool seen_clear_;
  uint16_t code_before_;
};

// Device emulation bit of the 16 bit PDI Control register 0x0140: 0x0141.0 "Copy R1 to R3" (ETG.1000.4 Table 35),
// set if the ESC emulates the AL Status by copying AL Control (ETG.1000.6 Table 13 "Strict AL Control")
constexpr uint16_t PDI_CONTROL_DEVICE_EMULATION = 0x0100;

constexpr bool has_device_emulation(const uint16_t pdi_control)
{
  return (pdi_control & PDI_CONTROL_DEVICE_EMULATION) != 0;
}

// The AL Control value requesting a state: while the Error Flag is set a device rejects every request but Init
// unless it carries the Ack Flag, which then clears the Error Flag (ETG.1000.6 Table 103). Devices with device
// emulation copy the Ack Flag into the Error Flag instead, so they never get it (ETG.1500 5.3.3)
constexpr uint16_t al_control_request(const ec_state target_state, const uint16_t al_status,
                                      const bool device_emulation)
{
  return has_error_indication(al_status) && !device_emulation ? static_cast<uint16_t>(target_state | EC_STATE_ACK) :
                                                                static_cast<uint16_t>(target_state);
}

// The master shall ignore the AL Status Code while the Error Flag is clear (ETG.1000.6 6.4.1.1)
constexpr uint16_t valid_al_status_code(const uint16_t al_status, const uint16_t al_status_code)
{
  return has_error_indication(al_status) ? al_status_code : 0;
}

/**
 * @brief Working counters of one process data cycle and their values with all devices operational
 */
struct ProcessDataCounters
{
  int total;             ///< inputs + 2 * outputs, EC_NOFRAME if no frame arrived
  int expected_total;    ///< 0 if no device has process data
  int inputs;            ///< inputs only, not used unless separate_inputs is set
  int expected_inputs;   ///< devices with inputs
  bool separate_inputs;  ///< inputs and outputs use their own datagrams (LRD and LWR instead of LRW)
};

/**
 * @brief Checks whether all devices processed the process data of a cycle
 * @param counters working counters of the cycle
 * @return true if the total matches exactly or if there is no process data
 */
constexpr bool process_data_complete(const ProcessDataCounters& counters)
{
  return counters.expected_total == 0 || counters.total == counters.expected_total;
}

/**
 * @brief Checks whether the inputs of a cycle may be passed on to the devices
 *
 * A device that delivers no inputs leaves zeros in the frame, so all devices have to deliver theirs. A device that
 * only stopped processing its outputs, because it left Operational, still delivers valid inputs with its error.
 * @param counters working counters of the cycle
 * @param operational true if all devices reached Operational. Without separate inputs a device in SafeOp can not be
 * told from a missing one, so every received frame counts before
 * @return true if every device delivered its inputs
 */
constexpr bool inputs_usable(const ProcessDataCounters& counters, const bool operational)
{
  if (counters.total == EC_NOFRAME) {
    return false;
  }
  if (counters.separate_inputs) {
    return counters.inputs == counters.expected_inputs;
  }
  return !operational || process_data_complete(counters);
}

/**
 * @brief Detects a bus on which not all devices process the process data any more
 * @note update() is lock free and must be called by one thread only, fault() can be called from any thread
 */
class ProcessDataMonitor
{
public:
  /**
   * @param max_consecutive_incomplete_cycles incomplete cycles in a row that are tolerated before they are a fault
   */
  explicit ProcessDataMonitor(const std::size_t max_consecutive_incomplete_cycles)
    : max_consecutive_incomplete_cycles_(max_consecutive_incomplete_cycles)
  {
  }

  /**
   * @brief Takes the result of one cycle of an operational bus into account
   * @param complete result of process_data_complete()
   */
  void update(const bool complete)
  {
    consecutive_incomplete_cycles_ = complete ? 0 : consecutive_incomplete_cycles_ + 1;
    fault_.store(consecutive_incomplete_cycles_ > max_consecutive_incomplete_cycles_, std::memory_order_relaxed);
  }

  /**
   * @brief Reports the fault
   * @return true from more than the tolerated number of incomplete cycles in a row until the next complete cycle
   */
  bool fault() const
  {
    return fault_.load(std::memory_order_relaxed);
  }

private:
  const std::size_t max_consecutive_incomplete_cycles_;
  std::size_t consecutive_incomplete_cycles_{ 0 };
  std::atomic_bool fault_{ false };
};

// Time left until the deadline of a transition (ETG.2000: timeouts count from the request), 0 once it has passed
inline std::chrono::milliseconds remaining(const HighPrecisionClock::time_point deadline,
                                           const HighPrecisionClock::time_point now = HighPrecisionClock::now())
{
  if (deadline <= now) {
    return std::chrono::milliseconds{ 0 };
  }
  return std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
}
}  // namespace duatic::ecat_interface::internal::soem
