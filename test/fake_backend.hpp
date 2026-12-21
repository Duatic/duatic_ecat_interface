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

#include <cstdint>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

#include "duatic_ecat_interface/internal/backend_impl.hpp"

namespace duatic::ecat_interface::test
{
/**
 * @brief FakeBackend - backend without a network, its process data cycles are scripted by the test
 * Every device has one byte of outputs and one of inputs, each cycle a frame writes its input byte into the process
 * image of every device, whatever its working counter
 */
class FakeBackend final : public EthercatBus::BackendImpl
{
public:
  // Scripted outcome of one cycle
  struct Cycle
  {
    int working_counter{ 0 };
    uint8_t input{ 0 };
    // Every device delivered its inputs, whatever the working counter
    bool inputs_valid{ true };
  };

  static constexpr std::size_t device_count = 2;
  // Every device reads and writes its process data (LRW): 3 per device
  static constexpr int expected_working_counter = 3 * static_cast<int>(device_count);

  FakeBackend(const Parameters& params, EthercatBus* owner) : BackendImpl(params, owner)
  {
  }

  // The backend created last by the bus, see make_backend
  static FakeBackend* last;

  void queue_cycle(const Cycle& cycle)
  {
    cycles_.push_back(cycle);
  }

  std::size_t exchanged_cycles() const
  {
    return exchanged_cycles_;
  }

  Backend backend() const override
  {
    return Backend::Unknown;
  }

  int initialize() override
  {
    state_ = internal::BusState::Initialized;
    for (DeviceId id = 1; id <= device_count; ++id) {
      devices_.emplace_back(create_device(scan(id)));
    }
    return static_cast<int>(device_count);
  }

  void startup() override
  {
    for (const auto& device : devices_) {
      notify_startup(*device);
    }
    inputs_.assign(device_count, 0);
    outputs_.assign(device_count, 0);
    state_ = internal::BusState::Configured;
    for (const auto& device : devices_) {
      notify_pdo_configured(*device, 1, 1);
    }
  }

  void activate() override
  {
    for (const auto& device : devices_) {
      notify_pre_activate(*device);
    }
    state_ = internal::BusState::Activated;
    for (const auto& device : devices_) {
      notify_post_activate(*device);
    }
  }

  void shutdown() override
  {
    for (const auto& device : devices_) {
      notify_pre_shutdown(*device);
    }
    state_ = internal::BusState::Shutdown;
    devices_.clear();
  }

  internal::BusState get_bus_state() const override
  {
    return state_;
  }

  internal::ProcessDataCycle exchange_process_data() override
  {
    if (cycles_.empty()) {
      throw std::logic_error("FakeBackend: no cycle queued");
    }
    const auto cycle = cycles_.front();
    cycles_.pop_front();
    ++exchanged_cycles_;
    inputs_.assign(device_count, cycle.input);
    return internal::ProcessDataCycle{ .valid = cycle.working_counter == expected_working_counter,
                                       .inputs_valid = cycle.inputs_valid };
  }

  // All devices reach Operational with the first service update
  bool update_service() override
  {
    if (state_ == internal::BusState::Activated) {
      state_ = internal::BusState::Operational;
    }
    return true;
  }

  EthercatDevicePtr acquire_device(const DeviceId device_id) override
  {
    for (const auto& device : devices_) {
      if (device->get_device_id() == device_id) {
        return device;
      }
    }
    throw DeviceNotFound("FakeBackend: no device " + std::to_string(device_id));
  }

  bool has_device_on_bus(const DeviceId device_id) const override
  {
    return device_id > 0 && device_id <= device_count;
  }

  std::vector<DeviceInfo> scan() override
  {
    std::vector<DeviceInfo> result;
    for (DeviceId id = 1; id <= device_count; ++id) {
      result.push_back(scan(id));
    }
    return result;
  }

  DeviceInfo scan(const DeviceId device_id) override
  {
    return DeviceInfo{ .id = device_id, .name = "fake" };
  }

  void read_rx_pdo(const DeviceId device_id, std::span<uint8_t> data) const override
  {
    data[0] = outputs_.at(device_id - 1U);
  }

  void write_rx_pdo(const DeviceId device_id, std::span<const uint8_t> data) override
  {
    outputs_.at(device_id - 1U) = data[0];
  }

  void read_tx_pdo(const DeviceId device_id, std::span<uint8_t> data) const override
  {
    data[0] = inputs_.at(device_id - 1U);
  }

  DiagnosticsSnapshot diagnostics(bool) override
  {
    return DiagnosticsSnapshot{};
  }

  std::vector<MailboxEvent> pop_mailbox_events() override
  {
    return {};
  }

  // Not needed by the tests
  std::vector<SDOEntry> read_od_from_device(const DeviceId, bool) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  bool change_device_state(const DeviceId, const EthercatDeviceState, bool) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  SDOReadResult read_sdo_untyped(std::span<uint8_t>, const DeviceId, const SDOIndex, const SDOSubIndex, bool) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  void read_sdo_untyped_async(const SDOReadCallback&, std::span<uint8_t>, const DeviceId, const SDOIndex,
                              const SDOSubIndex, bool) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  SDOWriteResult write_sdo_untyped(std::span<const uint8_t>, const DeviceId, const SDOIndex, const SDOSubIndex) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  void write_sdo_untyped_async(const SDOWriteCallback&, std::span<const uint8_t>, const DeviceId, const SDOIndex,
                               const SDOSubIndex) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  FoEWriteResult foe_write(const DeviceId, const std::string&, std::span<const uint8_t>) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  FoEReadValue foe_read(const DeviceId, const std::string&, std::span<uint8_t>) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  RegisterReadResult read_register_untyped(std::span<uint8_t>, const DeviceId, const RegisterAddress) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  RegisterWriteResult write_register_untyped(std::span<const uint8_t>, const DeviceId, const RegisterAddress) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

  EepromReadResult read_eeprom_untyped(std::span<uint8_t>, const DeviceId, const EepromWordAddress) override
  {
    throw std::logic_error("FakeBackend: not supported");
  }

private:
  internal::BusState state_{ internal::BusState::PreInit };
  std::deque<Cycle> cycles_;
  std::size_t exchanged_cycles_{ 0 };
  std::vector<uint8_t> inputs_;
  std::vector<uint8_t> outputs_;
};
}  // namespace duatic::ecat_interface::test
