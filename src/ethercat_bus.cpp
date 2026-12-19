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

#include "duatic_ecat_interface/ethercat_bus.hpp"

#include <algorithm>  // NOLINT(build/include_order)
#include <optional>   // NOLINT(build/include_order)

#include <duatic_message_logger/log.hpp>

#include "duatic_ecat_interface/exceptions.hpp"
#include "duatic_ecat_interface/ethercat_device.hpp"
#include "duatic_ecat_interface/object_dictionary.hpp"

#include "duatic_ecat_interface/internal/backend_impl.hpp"
#include "duatic_ecat_interface/internal/nic.hpp"

// Backend independent part of the EthercatBus, everything backend specific is forwarded to the BackendImpl
namespace duatic::ecat_interface
{

// Pimpl - redirections
EthercatBus::EthercatBus(const Parameters& params) : logger_(logging::get_logger("EthercatBus"))
{
  // NOTE we pass a pointer to ourself on purpose to the backend as this is the best way to
  // dispatch calls to the actual ethercat device classes
  impl_ = internal::make_backend(params, this);
}

EthercatBus::~EthercatBus()
{
  // The pre-shutdown hooks of the devices still need the bus
  try {
    impl_->shutdown();
  } catch (const std::exception& ex) {
    logging::fatal(logger_) << "Exception during shutdown: " << ex.what();
  }
  for (auto& device : impl_->get_devices()) {
    device->clear_bus();
  }
}

int EthercatBus::initialize()
{
  return impl_->initialize();
}

EthercatDevicePtr EthercatBus::acquire_device(const DeviceId device_id)
{
  return impl_->acquire_device(device_id);
}

std::optional<std::chrono::nanoseconds> EthercatBus::update_rt()
{
  const auto state = impl_->get_bus_state();
  if (state != internal::BusState::Activated && state != internal::BusState::Operational) {
    throw BackendError("The bus object can only be spun in 'Activated' or 'Operational' state", impl_->backend());
  }
  const auto max_invalid_cycles = impl_->get_parameters().max_consecutive_invalid_cycles;
  // Obtain the current timestamp we stamp on the read /write times
  const auto now = HighPrecisionClock::now();
  // Take the latest tx pdo state from every device
  for (const auto& device : impl_->get_devices()) {
    dispatch_device_update_write(*device, now);
  }

  const auto cycle = impl_->exchange_process_data();
  // While activating, devices still in SafeOp leave the process data incomplete
  const bool gated = state == internal::BusState::Operational;

  if (cycle.valid) {
    consecutive_invalid_cycles_.store(0, std::memory_order_relaxed);
    if (process_data_fault_.exchange(false, std::memory_order_relaxed)) {
      logging::warning(logger_) << "Process data fault cleared by a valid cycle";
    }
  } else {
    invalid_cycles_.fetch_add(1, std::memory_order_relaxed);
  }

  // Update the pdo state of every device, after an invalid cycle they keep their last valid inputs
  if (cycle.valid || (!gated && cycle.inputs_valid)) {
    for (const auto& device : impl_->get_devices()) {
      dispatch_device_update_read(*device, now);
    }
  }

  if (!cycle.valid && gated &&
      consecutive_invalid_cycles_.fetch_add(1, std::memory_order_relaxed) + 1 > max_invalid_cycles) {
    if (!process_data_fault_.exchange(true, std::memory_order_relaxed)) {
      logging::fatal(logger_) << "Process data fault - more than " << max_invalid_cycles << " invalid cycles in a row";
    }
    throw BackendError("Process data fault - more than " + std::to_string(max_invalid_cycles) +
                           " invalid cycles in a row",
                       impl_->backend());
  }
  return cycle.dc_correction;
}

bool EthercatBus::update_service()
{
  return impl_->update_service();
}

const EthercatBus::Parameters& EthercatBus::get_parameters() const
{
  return impl_->get_parameters();
}

bool EthercatBus::has_device(const DeviceId device_id) const
{
  return impl_->has_device(device_id);
}

bool EthercatBus::has_device_on_bus(const DeviceId device_id) const
{
  return impl_->has_device_on_bus(device_id);
}

SDOReadResult EthercatBus::read_sdo_untyped(std::span<uint8_t> data, const DeviceId device_id, const SDOIndex index,
                                            const SDOSubIndex sub_index, bool check_size)
{
  return impl_->read_sdo_untyped(data, device_id, index, sub_index, check_size);
}

void EthercatBus::read_sdo_untyped(std::span<uint8_t> data, const DeviceId device_id, const SDOIndex index,
                                   const SDOSubIndex sub_index, const SDOReadCallback& cb, bool check_size)
{
  impl_->read_sdo_untyped_async(cb, data, device_id, index, sub_index, check_size);
}

SDOWriteResult EthercatBus::write_sdo_untyped(std::span<const uint8_t> data, const DeviceId device_id,
                                              const SDOIndex index, const SDOSubIndex sub_index)
{
  return impl_->write_sdo_untyped(data, device_id, index, sub_index);
}

void EthercatBus::write_sdo_untyped(std::span<const uint8_t> data, const DeviceId device_id, const SDOIndex index,
                                    const SDOSubIndex sub_index, const SDOWriteCallback& cb)
{
  impl_->write_sdo_untyped_async(cb, data, device_id, index, sub_index);
}

ObjectDictionary EthercatBus::read_od(const DeviceId device_id, bool full_read)
{
  return ObjectDictionary{ impl_->read_od_from_device(device_id, full_read) };
}

std::vector<DeviceInfo> EthercatBus::scan()
{
  return impl_->scan();
}

void EthercatBus::startup()
{
  impl_->startup();
}

void EthercatBus::activate()
{
  impl_->activate();
}

void EthercatBus::shutdown()
{
  impl_->shutdown();
}

std::vector<std::string> EthercatBus::list_interfaces()
{
  return nic::list_interfaces();
}

Backend EthercatBus::used_backend() const
{
  return impl_->backend();
}

DeviceInfo EthercatBus::scan(const DeviceId device_id)
{
  return impl_->scan(device_id);
}

void EthercatBus::read_rx_pdo(const DeviceId device_id, std::span<uint8_t> data) const
{
  impl_->read_rx_pdo(device_id, data);
}

void EthercatBus::write_rx_pdo(const DeviceId device_id, std::span<const uint8_t> data)
{
  impl_->write_rx_pdo(device_id, data);
}

void EthercatBus::read_tx_pdo(const DeviceId device_id, std::span<uint8_t> data) const
{
  impl_->read_tx_pdo(device_id, data);
}

template <SDOValueType T>
SDOReadValue<T> EthercatBus::sdo_read(const DeviceId device_id, const SDOIndex index, const SDOSubIndex sub_index)
{
  static_assert(!std::is_same_v<T, std::string>);
  // This is the actual data instance we use
  T data{};
  // And this is just a safe representation (pointer + size) to it
  std::span<uint8_t> buffer(reinterpret_cast<uint8_t*>(&data), sizeof(T));

  const auto result = read_sdo_untyped(buffer, device_id, index, sub_index);
  // Read was not successful
  if (!result) {
    return SDOReadValue<T>(result);
  }
  return SDOReadValue<T>(result, data);
}

template <>
SDOReadValue<std::string> EthercatBus::sdo_read<std::string>(const DeviceId device_id, const SDOIndex index,
                                                             const SDOSubIndex sub_index)
{
  // Create a buffer of the maximum possible string length
  std::vector<char> data(maximum_visible_string_size, 0);
  // Create a uint8_t span representation of it
  std::span<uint8_t> buffer(reinterpret_cast<uint8_t*>(data.data()), data.size());
  const auto result =
      read_sdo_untyped(buffer, device_id, index, sub_index, false /*do not perform size check for string reads*/);
  if (!result) {
    // Something during the read failed
    return SDOReadValue<std::string>(result);
  }

  // Create an std::string out of it
  const std::string_view raw{ data.data(), std::min<std::size_t>(result.actual_size_read, data.size()) };
  const auto text = raw.substr(0, raw.find('\0'));
  return SDOReadValue<std::string>(result, std::string(text));
}

template SDOReadValue<bool> EthercatBus::sdo_read<bool>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<uint8_t> EthercatBus::sdo_read<uint8_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<int8_t> EthercatBus::sdo_read<int8_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<uint16_t> EthercatBus::sdo_read<uint16_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<int16_t> EthercatBus::sdo_read<int16_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<uint32_t> EthercatBus::sdo_read<uint32_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<int32_t> EthercatBus::sdo_read<int32_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<uint64_t> EthercatBus::sdo_read<uint64_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<int64_t> EthercatBus::sdo_read<int64_t>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<float> EthercatBus::sdo_read<float>(DeviceId, SDOIndex, SDOSubIndex);
template SDOReadValue<double> EthercatBus::sdo_read<double>(DeviceId, SDOIndex, SDOSubIndex);

template <SDOValueType T>
SDOWriteResult EthercatBus::sdo_write(const DeviceId device_id, const T value, const SDOIndex index,
                                      const SDOSubIndex sub_index)
{
  // Call by value makes this function safer in case the call needs to be queued
  std::span<const uint8_t> data(reinterpret_cast<const uint8_t*>(&value), sizeof(T));
  return write_sdo_untyped(data, device_id, index, sub_index);
}

template <>
SDOWriteResult EthercatBus::sdo_write<std::string>(const DeviceId device_id, const std::string value,
                                                   const SDOIndex index, const SDOSubIndex sub_index)
{
  // Call by value makes this function safer in case the call needs to be queued
  std::span<const uint8_t> data(reinterpret_cast<const uint8_t*>(value.data()), value.size());
  return write_sdo_untyped(data, device_id, index, sub_index);
}

template SDOWriteResult EthercatBus::sdo_write<bool>(DeviceId, const bool, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<uint8_t>(DeviceId, const uint8_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<int8_t>(DeviceId, const int8_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<uint16_t>(DeviceId, const uint16_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<int16_t>(DeviceId, const int16_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<uint32_t>(DeviceId, const uint32_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<int32_t>(DeviceId, const int32_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<uint64_t>(DeviceId, const uint64_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<int64_t>(DeviceId, const int64_t, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<float>(DeviceId, const float, SDOIndex, SDOSubIndex);
template SDOWriteResult EthercatBus::sdo_write<double>(DeviceId, const double, SDOIndex, SDOSubIndex);

FoEWriteResult EthercatBus::foe_write(const DeviceId device_id, const std::string& file_name,
                                      std::span<const uint8_t> data)
{
  return impl_->foe_write(device_id, file_name, data);
}

FoEReadValue EthercatBus::foe_read(const DeviceId device_id, const std::string& file_name, std::span<uint8_t> buffer)
{
  return impl_->foe_read(device_id, file_name, buffer);
}

bool EthercatBus::change_device_state(const DeviceId device_id, const EthercatDeviceState target_state, bool blocking)
{
  return impl_->change_device_state(device_id, target_state, blocking);
}

RegisterReadResult EthercatBus::read_register_untyped(std::span<uint8_t> data, const DeviceId device_id,
                                                      const RegisterAddress address)
{
  return impl_->read_register_untyped(data, device_id, address);
}

RegisterWriteResult EthercatBus::write_register_untyped(std::span<const uint8_t> data, const DeviceId device_id,
                                                        const RegisterAddress address)
{
  return impl_->write_register_untyped(data, device_id, address);
}

EepromReadResult EthercatBus::read_eeprom_untyped(std::span<uint8_t> data, const DeviceId device_id,
                                                  const EepromWordAddress word_address)
{
  return impl_->read_eeprom_untyped(data, device_id, word_address);
}

template <EthercatValueType T>
RegisterReadValue<T> EthercatBus::register_read(const DeviceId device_id, const RegisterAddress address)
{
  // This is the actual data instance we use
  T data{};
  // And this is just a safe representation (pointer + size) to it
  std::span<uint8_t> buffer(reinterpret_cast<uint8_t*>(&data), sizeof(T));

  const auto result = read_register_untyped(buffer, device_id, address);
  if (!result) {
    return RegisterReadValue<T>(result);
  }
  return RegisterReadValue<T>(result, data);
}

template RegisterReadValue<bool> EthercatBus::register_read<bool>(DeviceId, RegisterAddress);
template RegisterReadValue<uint8_t> EthercatBus::register_read<uint8_t>(DeviceId, RegisterAddress);
template RegisterReadValue<int8_t> EthercatBus::register_read<int8_t>(DeviceId, RegisterAddress);
template RegisterReadValue<uint16_t> EthercatBus::register_read<uint16_t>(DeviceId, RegisterAddress);
template RegisterReadValue<int16_t> EthercatBus::register_read<int16_t>(DeviceId, RegisterAddress);
template RegisterReadValue<uint32_t> EthercatBus::register_read<uint32_t>(DeviceId, RegisterAddress);
template RegisterReadValue<int32_t> EthercatBus::register_read<int32_t>(DeviceId, RegisterAddress);
template RegisterReadValue<uint64_t> EthercatBus::register_read<uint64_t>(DeviceId, RegisterAddress);
template RegisterReadValue<int64_t> EthercatBus::register_read<int64_t>(DeviceId, RegisterAddress);
template RegisterReadValue<float> EthercatBus::register_read<float>(DeviceId, RegisterAddress);
template RegisterReadValue<double> EthercatBus::register_read<double>(DeviceId, RegisterAddress);

template <EthercatValueType T>
RegisterWriteResult EthercatBus::register_write(const DeviceId device_id, const RegisterAddress address, const T data)
{
  // Call by value makes this function safer in case the call needs to be queued
  std::span<const uint8_t> data_wrap(reinterpret_cast<const uint8_t*>(&data), sizeof(T));
  return write_register_untyped(data_wrap, device_id, address);
}

template RegisterWriteResult EthercatBus::register_write<bool>(DeviceId, RegisterAddress, const bool);
template RegisterWriteResult EthercatBus::register_write<uint8_t>(DeviceId, RegisterAddress, const uint8_t);
template RegisterWriteResult EthercatBus::register_write<int8_t>(DeviceId, RegisterAddress, const int8_t);
template RegisterWriteResult EthercatBus::register_write<uint16_t>(DeviceId, RegisterAddress, const uint16_t);
template RegisterWriteResult EthercatBus::register_write<int16_t>(DeviceId, RegisterAddress, const int16_t);
template RegisterWriteResult EthercatBus::register_write<uint32_t>(DeviceId, RegisterAddress, const uint32_t);
template RegisterWriteResult EthercatBus::register_write<int32_t>(DeviceId, RegisterAddress, const int32_t);
template RegisterWriteResult EthercatBus::register_write<uint64_t>(DeviceId, RegisterAddress, const uint64_t);
template RegisterWriteResult EthercatBus::register_write<int64_t>(DeviceId, RegisterAddress, const int64_t);
template RegisterWriteResult EthercatBus::register_write<float>(DeviceId, RegisterAddress, const float);
template RegisterWriteResult EthercatBus::register_write<double>(DeviceId, RegisterAddress, const double);

DiagnosticsSnapshot EthercatBus::diagnostics(bool force_update)
{
  auto snapshot = impl_->diagnostics(force_update);
  snapshot.bus.invalid_cycles = invalid_cycles_.load(std::memory_order_relaxed);
  snapshot.bus.consecutive_invalid_cycles = consecutive_invalid_cycles_.load(std::memory_order_relaxed);
  snapshot.bus.process_data_fault = process_data_fault_.load(std::memory_order_relaxed);
  return snapshot;
}

std::vector<MailboxEvent> EthercatBus::pop_mailbox_events()
{
  return impl_->pop_mailbox_events();
}

// Dispatch functions into a specific ethercat device
void EthercatBus::dispatch_device_update_write(EthercatDevice& device, const HighPrecisionTimeStamp& tp)
{
  device.update_write(tp);
}

void EthercatBus::dispatch_device_update_read(EthercatDevice& device, const HighPrecisionTimeStamp& tp)
{
  device.update_read(tp);
}

}  // namespace duatic::ecat_interface
