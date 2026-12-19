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
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>  // NOLINT(build/include_order)
#include <string>
#include <vector>

#include "duatic_ecat_interface/ethercat_bus.hpp"
#include "duatic_ecat_interface/ethercat_device.hpp"
#include "duatic_ecat_interface/internal/bus_state.hpp"

namespace duatic::ecat_interface
{
namespace internal
{
/**
 * @brief Outcome of one cyclic process data exchange of a backend
 */
struct ProcessDataCycle
{
  // The inputs are complete and this cycle's, only then they reach the devices of an operational bus
  bool valid{ false };
  // Every device delivered its inputs, whatever the outputs; only then they reach the devices of an activating bus
  bool inputs_valid{ false };
  // Correction of the update rate while DC sync is active
  std::optional<std::chrono::nanoseconds> dc_correction{};
};

/**
 * @brief Result of waiting for devices to reach a requested state
 */
enum class TransitionOutcome : uint8_t
{
  Reached = 0,
  // At least one device refused the transition
  Refused = 1,
  // The timeout passed, or a device stopped answering
  TimedOut = 2
};
}  // namespace internal

/**
 * @brief INTERNAL abstract base of a backend implementation
 * @note this is an internal header and shall not be installed
 *
 * The EthercatBus forwards to it everything that depends on the master implementation. The devices are kept here so
 * that the bus can exchange their process data. The device hooks are triggered through the protected helpers, as
 * only the bus may reach them
 */
class EthercatBus::BackendImpl
{
public:
  using Parameters = EthercatBus::Parameters;

  BackendImpl(const Parameters& params, EthercatBus* owner) : params_(params), owner_(owner)
  {
  }

  virtual ~BackendImpl() = default;

  BackendImpl(const BackendImpl&) = delete;
  BackendImpl& operator=(const BackendImpl&) = delete;

  // Identification
  virtual Backend backend() const = 0;

  // Lifecycle, see the EthercatBus functions of the same name
  virtual int initialize() = 0;
  virtual void startup() = 0;
  virtual void activate() = 0;
  virtual void shutdown() = 0;
  virtual internal::BusState get_bus_state() const = 0;

  /**
   * @brief exchange_process_data - send the outputs and receive the inputs of one cycle
   * The bus writes the outputs of the devices before and reads their inputs afterwards
   * @note only called in the bus states 'Activated' and 'Operational'
   */
  virtual internal::ProcessDataCycle exchange_process_data() = 0;
  virtual bool update_service() = 0;

  // Devices
  virtual EthercatDevicePtr acquire_device(const DeviceId device_id) = 0;
  virtual bool has_device_on_bus(const DeviceId device_id) const = 0;
  virtual std::vector<DeviceInfo> scan() = 0;
  virtual DeviceInfo scan(const DeviceId device_id) = 0;
  virtual std::vector<SDOEntry> read_od_from_device(const DeviceId device_id, bool full_read) = 0;
  virtual bool change_device_state(const DeviceId device_id, const EthercatDeviceState target_state, bool blocking) = 0;

  // Mailbox
  virtual SDOReadResult read_sdo_untyped(std::span<uint8_t> data, const DeviceId device_id, const SDOIndex index,
                                         const SDOSubIndex sub_index, bool check_size) = 0;
  virtual void read_sdo_untyped_async(const SDOReadCallback& cb, std::span<uint8_t> data, const DeviceId device_id,
                                      const SDOIndex index, const SDOSubIndex sub_index, bool check_size) = 0;
  virtual SDOWriteResult write_sdo_untyped(std::span<const uint8_t> data, const DeviceId device_id,
                                           const SDOIndex index, const SDOSubIndex sub_index) = 0;
  virtual void write_sdo_untyped_async(const SDOWriteCallback& cb, std::span<const uint8_t> data,
                                       const DeviceId device_id, const SDOIndex index, const SDOSubIndex sub_index) = 0;
  virtual FoEWriteResult foe_write(const DeviceId device_id, const std::string& file_name,
                                   std::span<const uint8_t> data) = 0;
  virtual FoEReadValue foe_read(const DeviceId device_id, const std::string& file_name, std::span<uint8_t> buffer) = 0;

  // Process image
  virtual void read_rx_pdo(const DeviceId device_id, std::span<uint8_t> data) const = 0;
  virtual void write_rx_pdo(const DeviceId device_id, std::span<const uint8_t> data) = 0;
  virtual void read_tx_pdo(const DeviceId device_id, std::span<uint8_t> data) const = 0;

  // ESC registers and EEPROM
  virtual RegisterReadResult read_register_untyped(std::span<uint8_t> data, const DeviceId device_id,
                                                   const RegisterAddress address) = 0;
  virtual RegisterWriteResult write_register_untyped(std::span<const uint8_t> data, const DeviceId device_id,
                                                     const RegisterAddress address) = 0;
  virtual EepromReadResult read_eeprom_untyped(std::span<uint8_t> data, const DeviceId device_id,
                                               const EepromWordAddress word_address) = 0;

  // Diagnostics
  virtual DiagnosticsSnapshot diagnostics(bool force_update) = 0;
  virtual std::vector<MailboxEvent> pop_mailbox_events() = 0;

  const Parameters& get_parameters() const
  {
    return params_;
  }

  const std::vector<EthercatDevicePtr>& get_devices() const
  {
    return devices_;
  }

  bool has_device(const DeviceId device_id) const
  {
    return std::find_if(devices_.begin(), devices_.end(),
                        [&](const auto& d) { return d->get_device_id() == device_id; }) != devices_.end();
  }

protected:
  const Parameters params_;
  // Devices managed by the bus, created in initialize() and cleared in shutdown()
  std::vector<EthercatDevicePtr> devices_;

  EthercatDevicePtr create_device(const DeviceInfo& info) const
  {
    // The constructor is private to the bus, which std::make_shared cannot reach
    return EthercatDevicePtr(new EthercatDevice(owner_, info));
  }

  static void notify_startup(EthercatDevice& device)
  {
    device.on_startup();
  }

  static void notify_pdo_configured(EthercatDevice& device, std::size_t rx_pdo_size, std::size_t tx_pdo_size)
  {
    device.on_pdo_configured(rx_pdo_size, tx_pdo_size);
  }

  static void notify_pre_activate(EthercatDevice& device)
  {
    device.on_pre_activate();
  }

  static void notify_post_activate(EthercatDevice& device)
  {
    device.on_post_activate();
  }

  static void notify_pre_shutdown(EthercatDevice& device)
  {
    device.on_pre_shutdown();
  }

  static void notify_post_shutdown(EthercatDevice& device)
  {
    device.on_post_shutdown();
  }

private:
  // Owner of the devices, passed to every device created
  EthercatBus* owner_{ nullptr };
};

namespace internal
{
/**
 * @brief make_backend - construct the backend selected by the parameters
 * @throws BackendError if the selected backend is not compiled into this library
 */
std::unique_ptr<EthercatBus::BackendImpl> make_backend(const EthercatBus::Parameters& params, EthercatBus* owner);
}  // namespace internal
}  // namespace duatic::ecat_interface
