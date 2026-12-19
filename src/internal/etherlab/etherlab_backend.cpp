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

#include <etherlab_master_vendor/ecrt.h>          // NOLINT(build/include_order)
#include <etherlab_master_vendor/master/ioctl.h>  // NOLINT(build/include_order)

#include <fcntl.h>      // NOLINT(build/include_order)
#include <sys/ioctl.h>  // NOLINT(build/include_order)
#include <unistd.h>     // NOLINT(build/include_order)

#include <algorithm>     // NOLINT(build/include_order)
#include <array>         // NOLINT(build/include_order)
#include <atomic>        // NOLINT(build/include_order)
#include <cerrno>        // NOLINT(build/include_order)
#include <cstring>       // NOLINT(build/include_order)
#include <limits>        // NOLINT(build/include_order)
#include <mutex>         // NOLINT(build/include_order)
#include <optional>      // NOLINT(build/include_order)
#include <shared_mutex>  // NOLINT(build/include_order)
#include <stop_token>    // NOLINT(build/include_order)
#include <string>        // NOLINT(build/include_order)
#include <system_error>  // NOLINT(build/include_order)
#include <thread>        // NOLINT(build/include_order)
#include <vector>        // NOLINT(build/include_order)

#include <duatic_message_logger/log.hpp>

#include "duatic_ecat_interface/exceptions.hpp"
#include "duatic_ecat_interface/ethercat_device.hpp"
#include "duatic_ecat_interface/distributed_clock_sync.hpp"
#include "duatic_ecat_interface/priority_inheriting_mutex.hpp"

#include "duatic_ecat_interface/internal/backend_impl.hpp"
#include "duatic_ecat_interface/internal/etherlab/etherlab_backend.hpp"
#include "duatic_ecat_interface/internal/etherlab/bus_state.hpp"
#include "duatic_ecat_interface/internal/etherlab/mailbox.hpp"
#include "duatic_ecat_interface/internal/network.hpp"

// Implementation of the EthercatBus backend for the IgH EtherLab master
namespace duatic::ecat_interface::internal::etherlab
{
namespace
{
// ESC registers read by the backend (ETG.1000.4)
constexpr RegisterAddress register_dl_status = 0x0110;
constexpr RegisterAddress register_al_status_code = 0x0134;
constexpr RegisterAddress register_pdi_control = 0x0140;
constexpr RegisterAddress register_rx_error_counter = 0x0300;
constexpr RegisterAddress register_lost_link_counter = 0x0310;
constexpr RegisterAddress register_dc_system_time_difference = 0x092C;
constexpr RegisterAddress register_dc_sync_activation = 0x0981;
constexpr RegisterAddress register_dc_sync0_cycle_time = 0x09A0;

// Device emulation bit of the PDI Control register 0x0140 read as 16 bit: 0x0141.0 (ETG.1000.4 Table 35)
constexpr uint16_t pdi_control_device_emulation = 0x0100;

// AssignActivate with the cyclic unit and Sync0 active (registers 0x0980/0x0981), as SOEM's ecx_dcsync0 writes it
constexpr uint16_t dc_assign_activate_sync0 = 0x0300;

// Interval at which the master's view of the device states is polled while waiting for a transition
constexpr std::chrono::milliseconds state_poll_interval{ 1 };

// Records of the CoE emergency ring of every device
constexpr std::size_t emergency_ring_size = 16;

// update_rt() counts as cycling while its last exchange is at most this old
constexpr std::chrono::milliseconds cycle_liveness_timeout{ 100 };

// Interval of the frames a request exchanges itself when the bus has no cycle time
constexpr std::chrono::milliseconds request_frame_interval{ 1 };

// Cycles over which the application time follows the reference clock
constexpr int64_t application_time_tracking_cycles = 64;

// Ring position of a device on the master, the device ids start at 1
constexpr uint16_t position_of(const DeviceId device_id)
{
  return static_cast<uint16_t>(device_id - 1);
}

int64_t to_nanoseconds(const HighPrecisionTimeStamp tp)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(tp.time_since_epoch()).count();
}

std::string error_message(const int error)
{
  return std::system_category().message(-error);
}
}  // namespace

class EtherlabBackend final : public EthercatBus::BackendImpl
{
public:
  EtherlabBackend(const Parameters& params, EthercatBus* owner)
    : BackendImpl(params, owner)
    , logger_(logging::get_logger("Etherlab-Backend"))
    , dc_sync_(params.cycle_time, params_.master_send_offset)
  {
  }

  ~EtherlabBackend() override
  {
    try {
      shutdown();
    } catch (const std::exception& ex) {
      logging::fatal() << "Exception during shutdown: " << ex.what();
    }
  }

  Backend backend() const override
  {
    return Backend::Etherlab;
  }

  int initialize() override
  {
    if (get_bus_state() != BusState::PreInit) {
      throw BackendError("Bus is already initialized", Backend::Etherlab);
    }
    try {
      request_master();
    } catch (const BackendError&) {
      release_master();
      throw;
    }

    // The master scans the bus on its own (this includes requesting Init) - wait for the scan to finish
    ec_master_info_t master_info{};
    const auto scan_deadline = HighPrecisionClock::now() + params_.timeout_transition_back_to_init;
    while (true) {
      if (const int ret = ecrt_master(master_, &master_info); ret < 0) {
        release_master();
        throw BackendError("Failed to read the master information: " + error_message(ret), Backend::Etherlab, ret);
      }
      if (!master_info.scan_busy) {
        break;
      }
      if (HighPrecisionClock::now() > scan_deadline) {
        release_master();
        throw TransitionTimeout("The master did not finish scanning the bus - aborting initialization",
                                Backend::Etherlab);
      }
      std::this_thread::sleep_for(state_poll_interval);
    }
    if (master_info.slave_count == 0) {
      release_master();
      throw NoDevicesFound("No devices found on the bus", Backend::Etherlab, 0);
    }
    if (master_info.slave_count > std::numeric_limits<DeviceId>::max()) {
      release_master();
      throw BackendError("Too many devices on the bus", Backend::Etherlab);
    }
    const auto device_count = static_cast<DeviceId>(master_info.slave_count);

    std::vector<ec_ioctl_slave_t> raw_slaves(device_count);
    slaves_.assign(static_cast<std::size_t>(device_count) + 1, Slave{});
    for (DeviceId id = 1; id <= device_count; id++) {
      auto& raw = raw_slaves[id - 1U];
      if (const int ret = read_slave(id, raw); ret < 0) {
        release_master();
        throw BackendError("Failed to read the information of device " + std::to_string(id) + ": " + error_message(ret),
                           Backend::Etherlab, ret);
      }
      auto& slave = slaves_[id];
      slave.info = DeviceInfo{ .id = id,
                               .name = std::string(raw.name, strnlen(raw.name, sizeof(raw.name))),
                               .vendor_id = raw.vendor_id,
                               .product_id = raw.product_code,
                               .revision = raw.revision_number,
                               .has_dc = raw.dc_supported != 0 };
      slave.has_dc_system_time = raw.has_dc_system_time != 0;
      slave.mailbox_protocols = raw.mailbox_protocols;
      slave.sync_count = raw.sync_count;
      slave.sii_nwords = raw.sii_nwords;
    }

    // Needed for diagnostics
    latest_diagnostics_.slaves.resize(device_count);
    last_acknowledged_al_status_codes_.assign(static_cast<std::size_t>(device_count) + 1, 0);
    last_emergency_overruns_.assign(static_cast<std::size_t>(device_count) + 1, 0);
    capture_topology(raw_slaves);

    // Print some general information about some parameters
    if (is_diagnostics_enabled(params_.diagnostics.pdo_diagnostics)) {
      logging::info(logger_) << "Bus Diagnostics is enabled - this has a low impact on the timing";
    }
    if (is_diagnostics_enabled(params_.diagnostics.esc_diagnostics)) {
      logging::info(logger_) << "ESC Diagnostics is enabled - this has a high impact on the timing";
    }
    if (is_diagnostics_enabled(params_.diagnostics.esc_port_diagnostics)) {
      logging::info(logger_) << "ESC Port Diagnostics is enabled - this has a very high impact on the timing";
    }
    if (is_mailbox_polling_enabled()) {
      logging::info(logger_) << "Emergency polling is enabled - this has a low impact on the timing";
    }

    latest_diagnostics_.bus.link_up = master_info.link_up != 0;
    if (!latest_diagnostics_.bus.link_up) {
      logging::warning(logger_) << "EtherLab master " << params_.etherlab_master_index
                                << " reports no link - make sure the connection is properly established";
    }

    update_bus_state(BusState::Initialized);

    read_device_emulation();

    // The identification is compared while the devices are still in Init or PreOp
    if (const auto mismatches = compare_network(params_.expected_devices, scan()); !mismatches.empty()) {
      std::string description = "The network does not match the configured network:";
      for (const auto& mismatch : mismatches) {
        description += "\n  " + mismatch;
      }
      logging::error(logger_) << description;
      shutdown();
      throw BackendError(description, Backend::Etherlab);
    }

    // The master requests PreOp from every device on its own once its scan is done
    if (const auto outcome = wait_for_device_state(0, EthercatDeviceState::PreOp, params_.timeout_transition_preop);
        outcome != TransitionOutcome::Reached) {
      shutdown();
      if (outcome == TransitionOutcome::Refused) {
        throw TransitionRefused("Devices refused the 'PRE_OP' state - aborting initialization", Backend::Etherlab);
      }
      throw TransitionTimeout("Devices did not reach 'PRE_OP' state - aborting initialization", Backend::Etherlab);
    }

    for (DeviceId id = 1; id <= device_count; id++) {
      devices_.emplace_back(create_device(scan(id)));
    }

    return device_count;
  }

  std::shared_ptr<EthercatDevice> acquire_device(const DeviceId device_id) override
  {
    if (get_bus_state() != BusState::Initialized) {
      throw BackendError("You may only acquire devices in the bus state: 'Initialized'", Backend::Etherlab);
    }
    if (!has_device(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }

    const auto device = std::find_if(devices_.begin(), devices_.end(),
                                     [device_id](const auto& d) { return d->get_device_id() == device_id; });

    if (device == devices_.end()) {
      throw BackendError("Backend error - inconsistent device states in list", Backend::Etherlab);
    }

    return *device;
  }

  SDOReadResult read_sdo_untyped(std::span<uint8_t> data, const DeviceId device_id, const SDOIndex index,
                                 const SDOSubIndex sub_index, bool check_size) override
  {
    std::lock_guard<std::mutex> lock(mailbox_mutex_);
    // Only perform operations on an initialized bus
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Backend not initialized - cannot perform SDO operations", Backend::Etherlab);
    }
    // And only on devices that are actually on the bus
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    const auto service = serve_requests();
    // Emergencies that arrive meanwhile are never the result of this access
    drain_emergencies();

    std::size_t actual_size = 0;
    uint32_t abort_code = 0;
    const int ret = ecrt_master_sdo_upload(master_, position_of(device_id), index, sub_index, data.data(), data.size(),
                                           &actual_size, &abort_code);
    drain_emergencies();

    if (ret < 0) {
      const auto event = make_sdo_event(device_id, index, sub_index, ret, abort_code);
      report_mailbox_event(event);
      logging::error(logger_) << "Device id " << device_id << ": failed to read SDO (ID: 0x" << std::setfill('0')
                              << std::setw(4) << std::hex << index << ", SID 0x" << std::setfill('0') << std::setw(2)
                              << std::hex << static_cast<uint16_t>(sub_index) << "): " << event.description;
      return SDOReadResult{
        .success = false, .actual_size_read = 0, .working_counter = 0, .mailbox_diagnostics = event
      };
    }

    if (check_size && actual_size != data.size()) {
      logging::error(logger_) << "Device id  " << device_id << ": Size mismatch (expected " << data.size()
                              << " bytes, read " << actual_size << " bytes) for reading SDO (ID: 0x"
                              << std::setfill('0') << std::setw(4) << std::hex << index << ", SID 0x"
                              << std::setfill('0') << std::setw(2) << std::hex << static_cast<uint16_t>(sub_index)
                              << ").";
      throw BackendError("SDORead size mismatch", Backend::Etherlab, static_cast<int>(actual_size));
    }
    return SDOReadResult{ .success = true, .actual_size_read = actual_size, .working_counter = 1 };
  }

  void read_sdo_untyped_async(const SDOReadCallback& cb, std::span<uint8_t> data, const DeviceId device_id,
                              const SDOIndex index, const SDOSubIndex sub_index, bool check_size) override
  {
    const auto result = read_sdo_untyped(data, device_id, index, sub_index, check_size);
    cb(data, device_id, index, sub_index, result);
  }

  SDOWriteResult write_sdo_untyped(std::span<const uint8_t> data, const DeviceId device_id, const SDOIndex index,
                                   const SDOSubIndex sub_index) override
  {
    std::lock_guard<std::mutex> lock(mailbox_mutex_);
    // Only perform operations on an initialized bus
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Backend not initialized - cannot perform SDO operations", Backend::Etherlab);
    }
    // And only on devices that are actually on the bus
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    const auto service = serve_requests();
    drain_emergencies();

    uint32_t abort_code = 0;
    const int ret = ecrt_master_sdo_download(master_, position_of(device_id), index, sub_index, data.data(),
                                             data.size(), &abort_code);
    drain_emergencies();

    if (ret < 0) {
      const auto event = make_sdo_event(device_id, index, sub_index, ret, abort_code);
      report_mailbox_event(event);
      logging::error(logger_) << "Device id " << device_id << ": failed to write SDO (ID: 0x" << std::setfill('0')
                              << std::setw(4) << std::hex << index << ", SID 0x" << std::setfill('0') << std::setw(2)
                              << std::hex << static_cast<uint16_t>(sub_index) << "): " << event.description;
      return SDOWriteResult{ .success = false, .working_counter = 0, .mailbox_diagnostics = event };
    }
    return SDOWriteResult{ .success = true, .working_counter = 1 };
  }

  void write_sdo_untyped_async(const SDOWriteCallback& cb, std::span<const uint8_t> data, const DeviceId device_id,
                               const SDOIndex index, const SDOSubIndex sub_index) override
  {
    const auto result = write_sdo_untyped(data, device_id, index, sub_index);
    cb(device_id, index, sub_index, result);
  }

  void startup() override
  {
    if (get_bus_state() != BusState::Initialized) {
      throw BackendError("Cannot perform startup - bus needs to be in 'Initialized' state", Backend::Etherlab);
    }
    // Give the device the chance to prepare its pdo mapping
    for (auto& device : devices_) {
      notify_startup(*device);
    }

    try {
      configure_process_data();
    } catch (const BackendError&) {
      shutdown();
      throw;
    }

    update_bus_state(BusState::Configured);

    // Notify all devices that the pdos have now been configured
    for (auto& device : devices_) {
      const auto& slave = slaves_[device->get_device_id()];
      notify_pdo_configured(*device, slave.rx.size, slave.tx.size);
    }
  }

  void activate() override
  {
    if (get_bus_state() != BusState::Configured) {
      throw BackendError("Cannot perform activate - bus needs to be in 'Configured' state", Backend::Etherlab);
    }

    // Give the device the chance to perform any last steps before the master configures them
    for (auto& device : devices_) {
      notify_pre_activate(*device);
    }

    // Reset activation timestamp (needed in case of bus restart)
    activation_start_tp_ = std::nullopt;

    // The master configures the devices up to Operational by itself, driven by the frames update_rt() exchanges
    int ret = 0;
    {
      std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
      ret = ecrt_master_activate(master_);
      if (ret == 0) {
        output_domain_data_ = ecrt_domain_data(output_domain_);
        input_domain_data_ = ecrt_domain_data(input_domain_);
        app_time_offset_ns_.reset();
        reference_clock_time_.reset();
        last_exchange_ns_.store(0);
        master_active_.store(true);
      }
    }
    if (ret < 0) {
      shutdown();
      throw BackendError("Failed to activate the master: " + error_message(ret), Backend::Etherlab, ret);
    }
    log_domains();

    // As with SOEM the devices are awaited in SafeOp, the master takes them there through Init with frames that carry
    // no process data yet
    bool safeop_reached = false;
    std::optional<DeviceId> sync0_failed;
    {
      const auto service = serve_requests();
      safeop_reached = wait_for_device_state(
                           0, EthercatDeviceState::SafeOp,
                           params_.timeout_transition_preop +
                               transition_timeout(params_, EthercatDeviceState::PreOp, EthercatDeviceState::SafeOp),
                           true) == TransitionOutcome::Reached;
      for (DeviceId id = 1; safeop_reached && params_.dc_enabled && !sync0_failed && id < slaves_.size(); id++) {
        if (slaves_[id].info.has_dc && slaves_[id].has_dc_system_time && !verify_sync0(id)) {
          sync0_failed = id;
        }
      }
    }
    if (!safeop_reached) {
      shutdown();
      throw BackendError("Devices did not reach 'SAFE_OP' state - aborting activation", Backend::Etherlab);
    }
    if (sync0_failed) {
      shutdown();
      throw BackendError("SYNC0 setup failed on device " + std::to_string(*sync0_failed), Backend::Etherlab);
    }

    // Bus is now in activated state so the update method knows that it needs to wait for OPERATIONAL first
    update_bus_state(BusState::Activated);

    // Give the devices the chance to perform any last steps before the operational stage starts
    for (auto& device : devices_) {
      notify_post_activate(*device);
    }
  }

  void shutdown() override
  {
    shutdown(false);
  }

  void shutdown(const bool keep_devices)
  {
    // Bus is already shutdown - not need to do anything
    if (get_bus_state() == BusState::Shutdown) {
      return;
    }
    // The bus has not been initialized - only release what a failed initialize() left
    if (get_bus_state() == BusState::PreInit) {
      release_master();
      update_bus_state(BusState::Shutdown);
      return;
    }
    logging::info(logger_) << "Performing bus shutdown: EtherLab master " << params_.etherlab_master_index;
    // We only initialized the bus - just release the master
    if (get_bus_state() == BusState::Initialized) {
      std::scoped_lock lock(pdo_update_mutex_, state_mutex_, mailbox_mutex_);
      devices_.clear();
      update_bus_state(BusState::Shutdown);
      release_master();
      return;
    }
    // Check if we are in a state that we can shutdown (this is more as a fallback to detect errors)
    if (get_bus_state() != BusState::Configured && get_bus_state() != BusState::Activated &&
        get_bus_state() != BusState::Operational) {
      logging::fatal(logger_) << "Invalid BusState in shutdown: " << get_bus_state()
                              << " - dont know what to do (Critical Error)";
      throw BackendError("Invalid BusState in shutdown - dont know what to do", Backend::Etherlab);
    }
    {
      // No process data exchange is in flight once the state is set
      std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
      update_bus_state(BusState::ShuttingDown);
    }

    // As with SOEM the devices are notified in their current state without process data: their requests exchange
    // frames without it, so the staged outputs cannot overwrite what they write over the mailbox
    for (auto& device : devices_) {
      notify_pre_shutdown(*device);
    }
    // Deactivating hands the bus back to the master's own thread, which requests PreOp from every device
    deactivate_master();
    wait_for_device_state(0, EthercatDeviceState::PreOp,
                          transition_timeout(params_, EthercatDeviceState::Operational, EthercatDeviceState::PreOp));

    {
      std::scoped_lock lock(pdo_update_mutex_, state_mutex_, mailbox_mutex_);
      release_master();
      update_bus_state(BusState::Shutdown);
    }
    for (auto& device : devices_) {
      notify_post_shutdown(*device);
    }
    // The RT thread may still be iterating devices_ when the service thread shuts the bus down. It stops by
    // itself (update_rt() throws once the state is no longer Activated/Operational); the vector is destroyed with
    // the bus.
    // must be run after calling on post shutdown
    if (!keep_devices) {
      devices_.clear();
    }
  }

  /**
   * @brief check if the specific device has been found on the bus
   * @note this is different to "has_device" which checks if we handle a specific device
   */
  bool has_device_on_bus(const DeviceId id) const override
  {
    return id > 0 && id < slaves_.size();
  }

  bool update_service() override
  {
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown ||
        get_bus_state() == BusState::ShuttingDown) {
      throw BackendError("The bus object can only be spun in 'Activated' or 'Operational' state", Backend::Etherlab);
    }
    return internal_service_update();
  }

  std::vector<SDOEntry> read_od_from_device(const DeviceId device_id, bool /*full_read*/) override
  {
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Od cannot be read in state PreInit or Shutdown", Backend::Etherlab);
    }
    if (!has_device_on_bus(device_id)) {
      throw BackendError("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    // The master keeps the dictionary it fetches in the background without the object codes
    throw BackendError("Reading the object dictionary is not supported by the EtherLab backend, use the SOEM backend",
                       Backend::Etherlab);
  }

  std::vector<DeviceInfo> scan() override
  {
    if (get_bus_state() == BusState::PreInit) {
      throw BackendError("Need to initialize bus first for a scan", Backend::Etherlab);
    }
    std::vector<DeviceInfo> result;
    for (std::size_t id = 1; id < slaves_.size(); id++) {
      result.push_back(slaves_[id].info);
    }
    return result;
  }

  DeviceInfo scan(const DeviceId device_id) override
  {
    if (get_bus_state() == BusState::PreInit) {
      throw BackendError("Need to initialize bus first for a scan", Backend::Etherlab);
    }
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Cannot scan for device - it is not on the bus", Backend::Etherlab);
    }
    return slaves_[device_id].info;
  }

  void read_rx_pdo(const DeviceId device_id, std::span<uint8_t> data) const override
  {
    const auto& span = process_data_span(device_id, true);
    if (data.size() != span.size) {
      throw BackendError("Critical array size mismatch when reading rx pdo", Backend::Etherlab);
    }

    std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
    if (span.size > 0) {
      std::memcpy(data.data(), output_image_.data() + span.offset, span.size);
    }
  }

  void write_rx_pdo(const DeviceId device_id, std::span<const uint8_t> data) override
  {
    const auto& span = process_data_span(device_id, true);
    if (data.size() != span.size) {
      throw BackendError("PDO size mismatch - cannot assign", Backend::Etherlab);
    }

    // Staged and copied into the domain after the next receive, which overwrites the domain with the returned frame
    std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
    if (span.size > 0) {
      std::memcpy(output_image_.data() + span.offset, data.data(), span.size);
    }
  }

  void read_tx_pdo(const DeviceId device_id, std::span<uint8_t> data) const override
  {
    const auto& span = process_data_span(device_id, false);
    if (data.size() != span.size) {
      throw BackendError("Critical array size mismatch when reading tx pdo", Backend::Etherlab);
    }

    std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
    if (span.size > 0) {
      std::memcpy(data.data(), input_image_.data() + span.offset, span.size);
    }
  }

  FoEWriteResult foe_write(const DeviceId device_id, const std::string& file_name,
                           std::span<const uint8_t> data) override
  {
    std::lock_guard<std::mutex> lock(mailbox_mutex_);
    // Only perform operations on an initialized bus
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Backend not initialized - cannot perform file operations", Backend::Etherlab);
    }
    // And only on devices that are actually on the bus
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    const auto service = serve_requests();

    ec_ioctl_slave_foe_t io{};
    set_foe_file_name(io, file_name);
    io.slave_position = position_of(device_id);
    io.offset = 0;
    io.buffer_size = data.size();
    // Only read by the master
    io.buffer = const_cast<uint8_t*>(data.data());

    drain_emergencies();
    const int ret = device_ioctl(EC_IOCTL_SLAVE_FOE_WRITE, &io);
    drain_emergencies();

    if (ret < 0) {
      const auto event = make_foe_event(device_id, ret, io.result, io.error_code);
      report_mailbox_event(event);
      logging::error(logger_) << "Device id " << device_id << ": FoE write of \"" << file_name
                              << "\" failed: " << event.description;
      // IgH reports neither the bytes nor the packet number the device acknowledged before a failure
      return FoEWriteResult{ .success = false,
                             .working_counter = foe_working_counter(ret, io.result),
                             .mailbox_diagnostics = event };
    }
    // The master finished the transfer, so the device acknowledged every byte; IgH does not report the packet number
    return FoEWriteResult{ .success = true, .working_counter = 1, .bytes_transferred = data.size() };
  }

  FoEReadValue foe_read(const DeviceId device_id, const std::string& file_name, std::span<uint8_t> buffer) override
  {
    std::lock_guard<std::mutex> lock(mailbox_mutex_);
    // Only perform operations on an initialized bus
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Backend not initialized - cannot perform file operations", Backend::Etherlab);
    }
    // And only on devices that are actually on the bus
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    const auto service = serve_requests();

    ec_ioctl_slave_foe_t io{};
    set_foe_file_name(io, file_name);
    io.slave_position = position_of(device_id);
    io.offset = 0;
    io.buffer_size = buffer.size();
    io.buffer = buffer.data();

    drain_emergencies();
    const int ret = device_ioctl(EC_IOCTL_SLAVE_FOE_READ, &io);
    drain_emergencies();

    // packet_number stays 0: IgH does not report the packet number of a read

    if (ret < 0) {
      const auto event = make_foe_event(device_id, ret, io.result, io.error_code);
      report_mailbox_event(event);
      logging::error(logger_) << "Device id " << device_id << ": FoE read of \"" << file_name
                              << "\" failed: " << event.description;
      return FoEReadValue(FoEReadResult{ .success = false,
                                         .working_counter = foe_working_counter(ret, io.result),
                                         .actual_size_read = 0,
                                         .mailbox_diagnostics = event });
    }

    const auto actual_size = std::min(io.data_size, buffer.size());
    return FoEReadValue(FoEReadResult{ .success = true, .working_counter = 1, .actual_size_read = actual_size },
                        std::span(buffer.data(), actual_size));
  }

  bool change_device_state(const DeviceId device_id, const EthercatDeviceState target_state, bool blocking) override
  {
    const auto al_state = to_al_state(target_state);
    if (!al_state) {
      logging::warning(logger_) << "Cannot request the device state: " << target_state;
      return false;
    }
    if (device_id != 0 && !has_device_on_bus(device_id)) {
      logging::warning(logger_) << "Cannot change device target state - device not on bus: " << device_id;
      return false;
    }
    // The timeout depends on the transition, so the current state is needed
    const auto timeout = transition_timeout(params_, lowest_device_state(device_id), target_state);
    // Request the state change, the master then performs it (always passing Init on the way up)
    const bool res = request_device_state(device_id, *al_state);
    if (!res) {
      logging::warning(logger_) << "Failed to set desired target state (" << target_state << ")"
                                << "for device: " << device_id;
    }
    // Handle the case that the user does not want to block or that the set command failed
    if (!blocking || !res) {
      return res;
    }

    const bool success = wait_for_device_state(device_id, target_state, timeout) == TransitionOutcome::Reached;
    if (!success) {
      logging::warning(logger_) << "Device went not into desired target state within timeout";
    }
    return success;
  }

  RegisterReadResult read_register_untyped(std::span<uint8_t> data, const DeviceId device_id,
                                           const RegisterAddress address) override
  {
    // Only perform operations on an initialized bus
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Backend not initialized - cannot perform register operations", Backend::Etherlab);
    }
    // And only on devices that are actually on the bus
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    if (data.size() > std::numeric_limits<uint16_t>::max()) {
      throw std::logic_error("Requested data size too large");
    }

    const bool success = read_register(device_id, address, data);
    return RegisterReadResult{
      .success = success,
      .working_counter = success ? 1 : 0,
      .actual_size_read = data.size(),
      .data = data,
    };
  }

  RegisterWriteResult write_register_untyped(std::span<const uint8_t> data, const DeviceId device_id,
                                             const RegisterAddress address) override
  {
    // Only perform operations on an initialized bus
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Backend not initialized - cannot perform register operations", Backend::Etherlab);
    }
    // And only on devices that are actually on the bus
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    if (data.size() > std::numeric_limits<uint16_t>::max()) {
      throw std::logic_error("Requested data size too large");
    }
    const auto service = serve_requests();

    ec_ioctl_slave_reg_t io{};
    io.slave_position = position_of(device_id);
    io.emergency = 0;
    io.address = address;
    io.size = data.size();
    // Only read by the master
    io.data = const_cast<uint8_t*>(data.data());
    const bool success = device_ioctl(EC_IOCTL_SLAVE_REG_WRITE, &io) == 0;
    return RegisterWriteResult{ .success = success, .working_counter = success ? 1 : 0 };
  }

  EepromReadResult read_eeprom_untyped(std::span<uint8_t> data, const DeviceId device_id,
                                       const EepromWordAddress word_address) override
  {
    // Only perform operations on an initialized bus
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Backend not initialized - cannot perform eeprom operations", Backend::Etherlab);
    }
    // And only on devices that are actually on the bus
    if (!has_device_on_bus(device_id)) {
      throw DeviceNotFound("Device with id: " + std::to_string(device_id) + " not found on the bus", Backend::Etherlab);
    }
    if (data.size() % 2 != 0) {
      throw std::logic_error("The eeprom is read in 16 bit words, the data size must be even");
    }
    if (word_address + data.size() / 2 > 0x10000) {
      throw std::logic_error("Requested eeprom range exceeds the eeprom address space");
    }
    const std::size_t word_count = data.size() / 2;
    if (word_count == 0) {
      return EepromReadResult{ .success = true, .actual_size_read = 0, .data = data.first(0) };
    }

    // The master reads the eeprom while scanning and serves this copy, which ends with the last SII category
    const auto sii_words = slaves_[device_id].sii_nwords;
    if (word_address + word_count > sii_words) {
      logging::warning(logger_) << "Device id " << device_id << ": the master holds " << sii_words
                                << " eeprom words, cannot read up to word " << word_address + word_count;
      return EepromReadResult{};
    }

    ec_ioctl_slave_sii_t io{};
    io.slave_position = position_of(device_id);
    io.offset = word_address;
    io.nwords = static_cast<uint32_t>(word_count);
    // The master copies the words as stored in the eeprom (little endian) byte by byte
    io.words = reinterpret_cast<uint16_t*>(data.data());
    if (const int ret = device_ioctl(EC_IOCTL_SLAVE_SII_READ, &io); ret < 0) {
      logging::error(logger_) << "Device id " << device_id << ": failed to read the eeprom: " << error_message(ret);
      return EepromReadResult{};
    }
    return EepromReadResult{ .success = true, .actual_size_read = data.size(), .data = data };
  }

  DiagnosticsSnapshot diagnostics(bool force_update) override
  {
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Shutdown) {
      throw BackendError("Cannot access 'BusDiagnostics' on a not initialized bus", Backend::Etherlab);
    }
    // We allow in non operational bus state to directly obtain device and bus diagnostics
    // This is definitely not the prefered way but necessary for some applications
    if (force_update && (get_bus_state() == BusState::Operational || get_bus_state() == BusState::Activated ||
                         get_bus_state() == BusState::Configured)) {
      throw BackendError("Bus diagnostics force update may not be used when the bus is either in 'Operational' "
                         "or 'Activated' state !",
                         Backend::Etherlab);
    }

    if (force_update) {
      update_device_status();
      update_port_diagnostics();
    }
    DiagnosticsSnapshot snapshot;
    {
      std::lock_guard<std::mutex> lock(diagnostics_mutex_);
      snapshot = latest_diagnostics_;
    }
    // The RT thread only counts, lock free: the counters join the snapshot here
    snapshot.bus.frames_sent = frames_sent_.load(std::memory_order_relaxed);
    snapshot.bus.frames_lost = frames_lost_.load(std::memory_order_relaxed);
    snapshot.bus.wkc_mismatches = wkc_mismatches_.load(std::memory_order_relaxed);
    snapshot.timestamp = HighPrecisionClock::now();

    {
      std::lock_guard<std::mutex> lock(mailbox_status_mutex_);
      snapshot.mailbox = mailbox_status_;
    }

    return snapshot;
  }

  std::vector<MailboxEvent> pop_mailbox_events() override
  {
    std::vector<MailboxEvent> queued;
    std::lock_guard<std::mutex> lock(mailbox_status_mutex_);
    queued.swap(unsolicited_events_);
    return queued;
  }

  BusState get_bus_state() const override
  {
    return state_;
  }

  ProcessDataCycle exchange_process_data() override
  {
    ProcessDataCycle cycle{};
    unsigned int working_counter = 0;
    bool frame_lost = false;

    {
      std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
      // A concurrent shutdown deactivated the master or runs the pre-shutdown hooks without process data
      if (!master_active_.load() || get_bus_state() == BusState::ShuttingDown) {
        return cycle;
      }
      const auto now = HighPrecisionClock::now();

      // Fetch the frames of the last cycle; the master matches them by datagram index, a late frame never counts
      ecrt_master_receive(master_);
      cycle.valid = true;
      for (auto* domain : domains_) {
        ecrt_domain_process(domain);
        ec_domain_state_t state{};
        ecrt_domain_state(domain, &state);
        working_counter += state.working_counter;
        const auto wc_state = static_cast<WorkingCounterState>(state.wc_state);
        const auto size = domain == output_domain_ ? output_domain_size_ : input_domain_size_;
        if (domain == input_domain_) {
          cycle.inputs_valid = inputs_complete(input_domain_size_, wc_state, input_domain_ == output_domain_);
        }
        if (!domain_valid(size, wc_state)) {
          cycle.valid = false;
          frame_lost = frame_lost || wc_state == WorkingCounterState::Zero;
        }
      }
      if (input_domain_size_ > 0) {
        std::memcpy(input_image_.data(), input_domain_data_, input_domain_size_);
      }
      if (!cycle.valid) {
        logging::warning(low_wkc_throttle_, now, logger_,
                         "EtherLab master {} Working counter mismatch (pdo): {} expected wkc: {}",
                         params_.etherlab_master_index, working_counter, expected_working_counter_);
      }

      // Run DC clock pi controller to calculate a correction factor which then can be used by executor to shift the
      // update rate
      if (params_.dc_enabled && any_dc_ && cycle.valid) {
        uint32_t reference_time = 0;
        if (ecrt_master_reference_clock_time(master_, &reference_time) == 0) {
          const auto dc_time = reference_clock_time_.update(reference_time, last_application_time_);
          cycle.dc_correction = dc_sync_.update(std::chrono::nanoseconds{ static_cast<int64_t>(dc_time) });
          // The application time follows the reference clock, so the start times of later reconfigurations fit
          if (app_time_offset_ns_) {
            *app_time_offset_ns_ +=
                static_cast<int64_t>(dc_time - last_application_time_) / application_time_tracking_cycles;
          }
        }
      }

      for (const auto& span : output_spans_) {
        std::memcpy(output_domain_data_ + span.offset, output_image_.data() + span.offset, span.size);
      }

      last_application_time_ = application_time(now);
      ecrt_master_application_time(master_, last_application_time_);
      // Distribute the reference clock time to all devices, as SOEM does with every frame
      if (any_dc_) {
        ecrt_master_sync_slave_clocks(master_);
      }
      for (auto* domain : domains_) {
        ecrt_domain_queue(domain);
      }
      if (ecrt_master_send(master_) < 0) {
        logging::error(send_failure_throttle_, now, logger_, "Failed to send process data");
      }
      last_exchange_ns_.store(to_nanoseconds(now));
    }

    if (is_diagnostics_enabled(params_.diagnostics.pdo_diagnostics)) {
      count_pdo_frame(cycle.valid, frame_lost);
    }
    return cycle;
  }

private:
  // What the backend keeps per device
  struct Slave
  {
    DeviceInfo info{};
    bool has_dc_system_time{ false };
    uint16_t mailbox_protocols{ 0 };
    uint8_t sync_count{ 0 };
    uint32_t sii_nwords{ 0 };
    // Owned by the master, valid from startup() until the master is deactivated
    ec_slave_config_t* config{ nullptr };
    // Process data of the device in the output and the input domain
    ProcessDataSpan rx{};
    ProcessDataSpan tx{};
  };

  // Master, the requesting file descriptor is owned by libethercat
  ec_master_t* master_{ nullptr };
  // Guards the slave configurations, which libethercat frees on deactivation; never held across a blocking request
  std::shared_mutex configuration_mutex_;
  // Second read-write file descriptor of the master device, for the requests the application interface lacks
  int device_fd_{ -1 };
  std::atomic_bool master_active_{ false };
  // Index 0 unused, a device's id is its ring position + 1
  std::vector<Slave> slaves_;
  bool any_dc_{ false };

  // Process data: the output and the input domain are one domain (LRW) unless block_LRW asks for LWR and LRD
  ec_domain_t* output_domain_{ nullptr };
  ec_domain_t* input_domain_{ nullptr };
  // The distinct domains, in the order they were created
  std::vector<ec_domain_t*> domains_;
  std::size_t output_domain_size_{ 0 };
  std::size_t input_domain_size_{ 0 };
  uint8_t* output_domain_data_{ nullptr };
  uint8_t* input_domain_data_{ nullptr };
  unsigned int expected_working_counter_{ 0 };
  // Copies of the domains the devices access between cycles
  std::vector<uint8_t> output_image_;
  std::vector<uint8_t> input_image_;
  // Spans of every device's outputs, copied into the output domain every cycle
  std::vector<ProcessDataSpan> output_spans_;
  // Steady clock time of the last exchange in ns, 0 before the first one
  std::atomic<int64_t> last_exchange_ns_{ 0 };

  std::atomic<BusState> state_{ BusState::PreInit };
  std::optional<HighPrecisionTimeStamp> activation_start_tp_{};
  std::optional<HighPrecisionTimeStamp> last_mailbox_poll_tp_{};
  std::optional<HighPrecisionTimeStamp> last_esc_diagnostics_tp_{};

  // Everything update thread related
  mutable PriorityInheritingMutex pdo_update_mutex_;
  // SDO call sync
  std::mutex mailbox_mutex_;
  MailboxStatus mailbox_status_{};
  // Events no access could be attributed to (emergencies), until pop_mailbox_events() hands them out
  std::vector<MailboxEvent> unsolicited_events_;
  static constexpr std::size_t max_unsolicited_events = 64;
  mutable std::mutex mailbox_status_mutex_;
  // Per device id (index 0 unused), the emergency ring overruns counted so far
  std::vector<int> last_emergency_overruns_;
  // State change related
  std::mutex state_mutex_;
  // Per device id (index 0 unused), the AL Status Code that was logged last
  std::vector<uint16_t> last_acknowledged_al_status_codes_;

  // Backend logger
  logging::Logger logger_;

  // DC
  DCSyncController dc_sync_;
  ReferenceClockTime reference_clock_time_;
  // Offset of the application time to the steady clock
  std::optional<int64_t> app_time_offset_ns_{};
  uint64_t last_application_time_{ 0 };

  // Link-loss log lines of the RT thread: at most one per second each (RT thread only, no lock needed)
  logging::LogThrottle send_failure_throttle_{ std::chrono::seconds{ 1 } };
  logging::LogThrottle low_wkc_throttle_{ std::chrono::seconds{ 1 } };

  // Diagnostics
  // Counted by the RT thread (pdo_diagnostics), lock free; diagnostics() copies them into the snapshot
  std::atomic<uint64_t> frames_sent_{ 0 };
  std::atomic<uint64_t> frames_lost_{ 0 };
  std::atomic<uint64_t> wkc_mismatches_{ 0 };
  // Guarded by diagnostics_mutex_ - its bus counters stay unused, the atomics above are authoritative
  DiagnosticsSnapshot latest_diagnostics_;
  std::mutex diagnostics_mutex_;
  std::size_t current_selected_diagnostics_slave_ = 0;  // note this is starting at 0 (not device id index based)

  void update_bus_state(BusState state)
  {
    logging::info(logger_) << "Bus transitioning into state: " << state;
    state_ = state;
  }

  template <typename T>
  int device_ioctl(const unsigned long request, T* arg) const  // NOLINT(runtime/int)
  {
    const int ret = ::ioctl(device_fd_, request, arg);
    return ret < 0 ? -errno : ret;
  }

  void request_master()
  {
    if (ecrt_version_magic() != ECRT_VERSION_MAGIC) {
      throw BackendError("libethercat implements the application interface " + std::to_string(ecrt_version_magic()) +
                             ", this library was built against " + std::to_string(ECRT_VERSION_MAGIC),
                         Backend::Etherlab);
    }
    const auto index = params_.etherlab_master_index;
    const std::string path = "/dev/EtherCAT" + std::to_string(index);
    device_fd_ = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (device_fd_ < 0) {
      const int error = errno;
      throw BackendError("Failed to open " + path + ": " + error_message(-error) +
                             " - is the EtherCAT master module loaded and the device accessible?",
                         Backend::Etherlab, -error);
    }
    ec_ioctl_module_t module{};
    if (const int ret = device_ioctl(EC_IOCTL_MODULE, &module); ret < 0) {
      throw BackendError("Failed to read the EtherCAT master module information: " + error_message(ret),
                         Backend::Etherlab, ret);
    }
    // libethercat and this backend use the same ioctl interface, the module must match it
    if (module.ioctl_version_magic != EC_IOCTL_VERSION_MAGIC) {
      throw BackendError("The EtherCAT master module has the ioctl version " +
                             std::to_string(module.ioctl_version_magic) + ", libethercat and this library use " +
                             std::to_string(EC_IOCTL_VERSION_MAGIC) +
                             " - load a module built from the same IgH release",
                         Backend::Etherlab);
    }
    if (index >= module.master_count) {
      throw BackendError("EtherLab master " + std::to_string(index) + " does not exist, the module runs " +
                             std::to_string(module.master_count),
                         Backend::Etherlab);
    }
    master_ = ecrt_open_master(index);
    if (master_ == nullptr) {
      throw BackendError("Failed to open EtherLab master " + std::to_string(index), Backend::Etherlab);
    }
    if (const int ret = ecrt_master_reserve(master_); ret < 0) {
      if (ret == -EBUSY) {
        throw MasterInUse("EtherLab master " + std::to_string(index) + " is held by another application",
                          Backend::Etherlab, ret);
      }
      throw BackendError("Failed to reserve EtherLab master " + std::to_string(index) + ": " + error_message(ret),
                         Backend::Etherlab, ret);
    }
    logging::info(logger_) << "Requested EtherLab master " << index << " (" << path << ")";
  }

  // Deactivating frees the slave configurations and domains in libethercat
  void deactivate_master()
  {
    std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
    std::unique_lock<std::shared_mutex> configuration_lock(configuration_mutex_);
    if (!master_active_.load()) {
      return;
    }
    master_active_.store(false);
    if (const int ret = ecrt_master_deactivate(master_); ret < 0) {
      logging::error(logger_) << "Failed to deactivate the master: " << error_message(ret);
    }
    forget_configuration();
  }

  // Releasing an active master deactivates it, safe to call in any state
  void release_master()
  {
    std::unique_lock<std::shared_mutex> configuration_lock(configuration_mutex_);
    master_active_.store(false);
    if (master_ != nullptr) {
      ecrt_release_master(master_);
      master_ = nullptr;
    }
    forget_configuration();
    if (device_fd_ >= 0) {
      ::close(device_fd_);
      device_fd_ = -1;
    }
  }

  // Call with configuration_mutex_ held exclusively
  void forget_configuration()
  {
    output_domain_ = nullptr;
    input_domain_ = nullptr;
    output_domain_data_ = nullptr;
    input_domain_data_ = nullptr;
    domains_.clear();
    for (auto& slave : slaves_) {
      slave.config = nullptr;
    }
  }

  int read_slave(const DeviceId device_id, ec_ioctl_slave_t& slave) const
  {
    slave = ec_ioctl_slave_t{};
    slave.position = position_of(device_id);
    return device_ioctl(EC_IOCTL_SLAVE, &slave);
  }

  std::optional<uint8_t> read_al_state(const DeviceId device_id) const
  {
    ec_ioctl_slave_t slave{};
    if (read_slave(device_id, slave) < 0) {
      return std::nullopt;
    }
    return slave.al_state;
  }

  bool read_register(const DeviceId device_id, const RegisterAddress address, std::span<uint8_t> data) const
  {
    ec_ioctl_slave_reg_t io{};
    io.slave_position = position_of(device_id);
    io.emergency = 0;
    io.address = address;
    io.size = data.size();
    io.data = data.data();
    const auto service = serve_requests();
    return device_ioctl(EC_IOCTL_SLAVE_REG_READ, &io) == 0;
  }

  void capture_topology(const std::vector<ec_ioctl_slave_t>& raw_slaves)
  {
    // The master's topology: port 0 leads to the parent, the ports 3, 1, 2 to the children
    for (std::size_t i = 0; i < raw_slaves.size(); i++) {
      const auto& raw = raw_slaves[i];
      auto& topology = latest_diagnostics_.slaves[i].topology;
      for (std::size_t port = 0; port < topology.active_ports.size(); ++port) {
        // Open port with communication, as SOEM determines it from the DL Status
        topology.active_ports[port] =
            raw.ports[port].link.loop_closed == 0 && raw.ports[port].link.signal_detected != 0;
        topology.dc_port_receive_time_ns[port] = static_cast<int32_t>(raw.ports[port].receive_time);
        const auto child = raw.ports[port].next_slave;
        if (port != 0 && child < raw_slaves.size()) {
          auto& child_topology = latest_diagnostics_.slaves[child].topology;
          child_topology.parent = static_cast<DeviceId>(i + 1);
          child_topology.parent_port = static_cast<uint8_t>(port);
          child_topology.entry_port = 0;
        }
      }
      topology.propagation_delay_ns = static_cast<int32_t>(raw.transmission_delay);
    }
  }

  // Reads which devices emulate their AL Status - the ESC loads this from the SII at power-up
  void read_device_emulation()
  {
    for (DeviceId id = 1; id < slaves_.size(); id++) {
      std::array<uint8_t, 2> pdi_control{};
      if (!read_register(id, register_pdi_control, pdi_control)) {
        logging::warning(logger_) << "Device id " << id << ": failed to read the PDI control register";
        continue;
      }
      const auto value = static_cast<uint16_t>(pdi_control[0] | (pdi_control[1] << 8));
      latest_diagnostics_.slaves[id - 1U].device_emulation = (value & pdi_control_device_emulation) != 0;
    }
  }

  // The PDO assignment of a process data sync manager read over CoE, as SOEM reads it; nothing if it is not readable
  std::optional<std::vector<Pdo>> read_pdo_assignment_coe(const DeviceId device_id, const uint8_t sync_index)
  {
    const auto assign_index = static_cast<SDOIndex>(0x1C10 + sync_index);
    uint8_t pdo_count = 0;
    if (!upload_value(device_id, assign_index, 0, pdo_count)) {
      return std::nullopt;
    }
    std::vector<Pdo> pdos;
    for (unsigned int i = 1; i <= pdo_count; i++) {
      Pdo pdo{};
      uint8_t entry_count = 0;
      if (!upload_value(device_id, assign_index, static_cast<SDOSubIndex>(i), pdo.index) ||
          !upload_value(device_id, pdo.index, 0, entry_count)) {
        return std::nullopt;
      }
      for (unsigned int e = 1; e <= entry_count; e++) {
        uint32_t mapping = 0;
        if (!upload_value(device_id, pdo.index, static_cast<SDOSubIndex>(e), mapping)) {
          return std::nullopt;
        }
        pdo.entries.push_back(decode_pdo_mapping(mapping));
      }
      pdos.push_back(std::move(pdo));
    }
    return pdos;
  }

  // The PDO assignment of a sync manager as the master read it during its scan
  std::vector<Pdo> read_pdo_assignment_master(const DeviceId device_id, const uint8_t sync_index,
                                              const unsigned int pdo_count)
  {
    std::vector<Pdo> pdos;
    for (unsigned int i = 0; i < pdo_count; i++) {
      ec_pdo_info_t pdo_info{};
      if (const int ret =
              ecrt_master_get_pdo(master_, position_of(device_id), sync_index, static_cast<uint16_t>(i), &pdo_info);
          ret < 0) {
        throw BackendError("Failed to read the PDOs of device " + std::to_string(device_id) + ": " + error_message(ret),
                           Backend::Etherlab, ret);
      }
      Pdo pdo{ .index = pdo_info.index };
      for (unsigned int e = 0; e < pdo_info.n_entries; e++) {
        ec_pdo_entry_info_t entry{};
        if (const int ret = ecrt_master_get_pdo_entry(master_, position_of(device_id), sync_index,
                                                      static_cast<uint16_t>(i), static_cast<uint16_t>(e), &entry);
            ret < 0) {
          throw BackendError("Failed to read the PDO entries of device " + std::to_string(device_id) + ": " +
                                 error_message(ret),
                             Backend::Etherlab, ret);
        }
        pdo.entries.push_back(
            PdoEntry{ .index = entry.index, .subindex = entry.subindex, .bit_length = entry.bit_length });
      }
      pdos.push_back(std::move(pdo));
    }
    return pdos;
  }

  // The process data sync managers of a device with their PDOs. Read after on_startup(), which may change them
  std::vector<SyncManagerPdos> read_pdo_configuration(const DeviceId device_id)
  {
    const auto& slave = slaves_[device_id];
    std::vector<SyncManagerPdos> result;
    for (unsigned int sm = 0; sm < slave.sync_count; sm++) {
      ec_ioctl_slave_sync_t sync{};
      sync.slave_position = position_of(device_id);
      sync.sync_index = sm;
      if (const int ret = device_ioctl(EC_IOCTL_SLAVE_SYNC, &sync); ret < 0) {
        throw BackendError("Failed to read sync manager " + std::to_string(sm) + " of device " +
                               std::to_string(device_id) + ": " + error_message(ret),
                           Backend::Etherlab, ret);
      }
      if (!is_process_data_sync_manager(sync.control_register)) {
        continue;
      }
      SyncManagerPdos sync_manager{ .index = static_cast<uint8_t>(sm),
                                    .output = is_output_sync_manager(sync.control_register) };
      std::optional<std::vector<Pdo>> pdos{};
      if ((slave.mailbox_protocols & EC_MBOX_COE) != 0) {
        pdos = read_pdo_assignment_coe(device_id, sync_manager.index);
      }
      sync_manager.pdos =
          pdos ? std::move(*pdos) : read_pdo_assignment_master(device_id, sync_manager.index, sync.pdo_count);
      result.push_back(std::move(sync_manager));
    }
    return result;
  }

  template <typename T>
  bool upload_value(const DeviceId device_id, const SDOIndex index, const SDOSubIndex sub_index, T& value)
  {
    std::size_t size = 0;
    uint32_t abort_code = 0;
    const int ret = ecrt_master_sdo_upload(master_, position_of(device_id), index, sub_index,
                                           reinterpret_cast<uint8_t*>(&value), sizeof(T), &size, &abort_code);
    return ret == 0 && size == sizeof(T);
  }

  // Slave configurations from the scan and the devices' current PDO mapping, one domain per direction or one for both
  void configure_process_data()
  {
    output_domain_ = ecrt_master_create_domain(master_);
    input_domain_ = params_.block_LRW ? ecrt_master_create_domain(master_) : output_domain_;
    if (output_domain_ == nullptr || input_domain_ == nullptr) {
      throw BackendError("Failed to create the process data domains", Backend::Etherlab);
    }
    domains_ = { output_domain_ };
    if (input_domain_ != output_domain_) {
      domains_.push_back(input_domain_);
    }
    if (params_.cycle_time > std::chrono::nanoseconds{ 0 }) {
      const auto interval = std::chrono::duration_cast<std::chrono::microseconds>(params_.cycle_time).count();
      if (ecrt_master_set_send_interval(master_, static_cast<std::size_t>(std::max<int64_t>(interval, 1))) < 0) {
        logging::warning(logger_) << "Failed to set the send interval of the master";
      }
    }

    any_dc_ = false;
    std::size_t registered_output_bytes = 0;
    std::size_t registered_input_bytes = 0;
    for (DeviceId id = 1; id < slaves_.size(); id++) {
      auto& slave = slaves_[id];
      const auto sync_managers = read_pdo_configuration(id);

      // ecrt_slave_config_pdos() takes C arrays that point into each other
      std::vector<std::vector<ec_pdo_entry_info_t>> entries(sync_managers.size());
      std::vector<std::vector<ec_pdo_info_t>> pdos(sync_managers.size());
      std::vector<ec_sync_info_t> syncs;
      for (std::size_t s = 0; s < sync_managers.size(); s++) {
        const auto& sync_manager = sync_managers[s];
        for (const auto& pdo : sync_manager.pdos) {
          for (const auto& entry : pdo.entries) {
            entries[s].push_back(ec_pdo_entry_info_t{
                .index = entry.index, .subindex = entry.subindex, .bit_length = entry.bit_length });
          }
        }
        std::size_t first_entry = 0;
        for (const auto& pdo : sync_manager.pdos) {
          pdos[s].push_back(
              ec_pdo_info_t{ .index = pdo.index,
                             .n_entries = static_cast<unsigned int>(pdo.entries.size()),
                             .entries = pdo.entries.empty() ? nullptr : entries[s].data() + first_entry });
          first_entry += pdo.entries.size();
        }
        syncs.push_back(ec_sync_info_t{ .index = sync_manager.index,
                                        .dir = sync_manager.output ? EC_DIR_OUTPUT : EC_DIR_INPUT,
                                        .n_pdos = static_cast<unsigned int>(pdos[s].size()),
                                        .pdos = pdos[s].empty() ? nullptr : pdos[s].data(),
                                        .watchdog_mode = EC_WD_DEFAULT });
      }

      // Alias 0 addresses the device by its ring position
      auto* config = ecrt_master_slave_config(master_, 0, position_of(id), slave.info.vendor_id, slave.info.product_id);
      {
        std::unique_lock<std::shared_mutex> configuration_lock(configuration_mutex_);
        slave.config = config;
      }
      if (slave.config == nullptr) {
        throw BackendError("Failed to create the configuration of device " + std::to_string(id), Backend::Etherlab);
      }
      if (const int ret = ecrt_slave_config_pdos(slave.config, static_cast<unsigned int>(syncs.size()), syncs.data());
          ret < 0) {
        throw BackendError("Failed to configure the PDOs of device " + std::to_string(id) + ": " + error_message(ret),
                           Backend::Etherlab, ret);
      }
      if ((slave.mailbox_protocols & EC_MBOX_COE) != 0 &&
          ecrt_slave_config_emerg_size(slave.config, emergency_ring_size) < 0) {
        logging::warning(logger_) << "Device id " << id << ": failed to set up the emergency ring";
      }

      // Each direction's sync managers follow each other in their domain, so a device's process data is one span
      std::vector<SyncManagerImage> images;
      for (const bool output : { true, false }) {
        for (const auto& sync_manager : sync_managers) {
          const auto size = image_size(sync_manager);
          if (sync_manager.output != output || size == 0) {
            continue;
          }
          // The first entry of the sync manager places the whole sync manager into the domain
          const auto pdo = std::find_if(sync_manager.pdos.begin(), sync_manager.pdos.end(),
                                        [](const Pdo& p) { return !p.entries.empty(); });
          unsigned int bit_position = 0;
          const int offset = ecrt_slave_config_reg_pdo_entry_pos(
              slave.config, sync_manager.index, static_cast<unsigned int>(pdo - sync_manager.pdos.begin()), 0,
              output ? output_domain_ : input_domain_, &bit_position);
          if (offset < 0 || bit_position != 0) {
            throw BackendError("Failed to register the process data of device " + std::to_string(id) +
                                   " sync manager " + std::to_string(sync_manager.index),
                               Backend::Etherlab, offset);
          }
          images.push_back(
              SyncManagerImage{ .output = output, .offset = static_cast<std::size_t>(offset), .size = size });
          (output ? registered_output_bytes : registered_input_bytes) += size;
        }
      }
      const auto rx = device_span(images, true);
      const auto tx = device_span(images, false);
      if (!rx || !tx) {
        throw BackendError("The process data of device " + std::to_string(id) + " is not contiguous in its domain",
                           Backend::Etherlab);
      }
      slave.rx = *rx;
      slave.tx = *tx;

      // Setup dc sync (NOTE we only support sync0 at the moment)
      if (slave.info.has_dc && slave.has_dc_system_time) {
        any_dc_ = true;
        if (params_.dc_enabled) {
          if (const int ret = ecrt_slave_config_dc(slave.config, dc_assign_activate_sync0,
                                                   static_cast<uint32_t>(params_.cycle_time.count()),
                                                   static_cast<int32_t>(params_.dc_sync0_shift.count()), 0, 0);
              ret < 0) {
            throw BackendError("Failed to configure the distributed clock of device " + std::to_string(id),
                               Backend::Etherlab, ret);
          }
        }
      }
    }

    if (!any_dc_) {
      if (params_.dc_enabled) {
        logger_.error("No devices with DC support found on the bus");
        throw BackendError("No devices with DC support found on the bus but DC sync is enabled", Backend::Etherlab);
      }
      logger_.info("No devices with DC support found on the bus");
    }

    output_domain_size_ = ecrt_domain_size(output_domain_);
    input_domain_size_ = ecrt_domain_size(input_domain_);
    // The master places every registered sync manager into its domain, anything else is a failed query
    const auto expected_output_size =
        params_.block_LRW ? registered_output_bytes : registered_output_bytes + registered_input_bytes;
    const auto expected_input_size = params_.block_LRW ? registered_input_bytes : expected_output_size;
    if (output_domain_size_ != expected_output_size || input_domain_size_ != expected_input_size) {
      throw BackendError("The master reports domain sizes " + std::to_string(output_domain_size_) + " / " +
                             std::to_string(input_domain_size_) + " bytes for the registered " +
                             std::to_string(expected_output_size) + " / " + std::to_string(expected_input_size),
                         Backend::Etherlab);
    }
    output_image_.assign(output_domain_size_, 0);
    input_image_.assign(input_domain_size_, 0);
    output_spans_.clear();
    for (std::size_t id = 1; id < slaves_.size(); id++) {
      if (slaves_[id].rx.size > 0) {
        output_spans_.push_back(slaves_[id].rx);
      }
    }
    logging::info(logger_) << "Process data: " << output_domain_size_ << " output bytes, " << input_domain_size_
                           << " input bytes" << (params_.block_LRW ? " (LWR and LRD)" : " (LRW)");
  }

  // Logs the domains as the master finished them, the expected working counter is kept for the logs
  void log_domains()
  {
    expected_working_counter_ = 0;
    // The master numbers the domains in the order they were created
    for (uint32_t index = 0; index < domains_.size(); index++) {
      ec_ioctl_domain_t domain{};
      domain.index = index;
      if (device_ioctl(EC_IOCTL_DOMAIN, &domain) < 0) {
        continue;
      }
      expected_working_counter_ += domain.expected_working_counter;
      logging::info(logger_) << "Domain " << index << ": " << domain.data_size << " bytes, expected working counter "
                             << domain.expected_working_counter;
    }
  }

  const ProcessDataSpan& process_data_span(const DeviceId device_id, const bool output) const
  {
    if (get_bus_state() == BusState::PreInit || get_bus_state() == BusState::Initialized) {
      throw BackendError("Cannot access pdo for device - pdo needs to be configured first", Backend::Etherlab);
    }
    if (!has_device_on_bus(device_id)) {
      throw BackendError("Cannot access pdo for device - it is not on the bus", Backend::Etherlab);
    }
    return output ? slaves_[device_id].rx : slaves_[device_id].tx;
  }

  uint64_t application_time(const HighPrecisionTimeStamp now)
  {
    const auto now_ns = to_nanoseconds(now);
    if (!app_time_offset_ns_) {
      // The first application time is the phase of all Sync0 start times, aligned to the cycle as with SOEM
      const auto cycle = params_.cycle_time.count();
      app_time_offset_ns_ = cycle > 0 ? -(now_ns % cycle) : 0;
    }
    return static_cast<uint64_t>(now_ns + *app_time_offset_ns_);
  }

  bool cycling() const
  {
    return is_cycling(get_bus_state(), last_exchange_ns_.load(), to_nanoseconds(HighPrecisionClock::now()),
                      cycle_liveness_timeout);
  }

  // The diagnostics read registers only while the master is idle or update_rt() cycles, they never send frames
  bool requests_served() const
  {
    return !master_active_.load() || cycling();
  }

  // Frames without process data while the master is active and update_rt() does not exchange any
  void exchange_request_frames() const
  {
    if (!master_active_.load() || cycling()) {
      return;
    }
    std::lock_guard<PriorityInheritingMutex> lock(pdo_update_mutex_);
    // A concurrent shutdown deactivated the master or update_rt() resumed
    if (!master_active_.load() || cycling()) {
      return;
    }
    ecrt_master_receive(master_);
    ecrt_master_send(master_);
  }

  // Keeps the frames flowing until the returned thread is destroyed, so a blocking request of an active master ends
  // within the master's protocol timeouts
  std::jthread serve_requests() const
  {
    if (!master_active_.load()) {
      return {};
    }
    const auto interval = params_.cycle_time > std::chrono::nanoseconds{ 0 } ?
                              params_.cycle_time :
                              std::chrono::nanoseconds{ request_frame_interval };
    return std::jthread([this, interval](const std::stop_token& stop) {
      while (!stop.stop_requested()) {
        exchange_request_frames();
        std::this_thread::sleep_for(interval);
      }
    });
  }

  bool request_device_state(const DeviceId device_id, const uint8_t al_state)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    bool success = true;
    for (DeviceId id = 1; id < slaves_.size(); id++) {
      if (device_id != 0 && id != device_id) {
        continue;
      }
      // Also clears the master's error flag of the device, so it retries a failed configuration
      ec_ioctl_slave_state_t request{};
      request.slave_position = position_of(id);
      request.al_state = al_state;
      if (const int ret = device_ioctl(EC_IOCTL_SLAVE_STATE, &request); ret < 0) {
        logging::warning(logger_) << "Device id " << id << ": state request failed: " << error_message(ret);
        success = false;
      }
    }
    return success;
  }

  // The lowest state of the device, or of all devices for id 0
  EthercatDeviceState lowest_device_state(const DeviceId device_id) const
  {
    uint8_t lowest = al_state_op;
    for (DeviceId id = 1; id < slaves_.size(); id++) {
      if (device_id != 0 && id != device_id) {
        continue;
      }
      const auto al_state = read_al_state(id);
      lowest = std::min<uint8_t>(lowest, al_state ? static_cast<uint8_t>(*al_state & 0x0F) : 0);
    }
    return from_al_state(lowest);
  }

  // Waits until the device, or every device for id 0, reached the state, or Operational with or_operational. Ends
  // early when a device refused it: the master sets its error flag and leaves it alone until the next state request
  TransitionOutcome wait_for_device_state(const DeviceId device_id, const EthercatDeviceState target_state,
                                          const std::chrono::milliseconds timeout, const bool or_operational = false)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto deadline = HighPrecisionClock::now() + timeout;
    while (true) {
      bool reached = true;
      for (DeviceId id = 1; id < slaves_.size(); id++) {
        if (device_id != 0 && id != device_id) {
          continue;
        }
        ec_ioctl_slave_t slave{};
        if (read_slave(id, slave) < 0) {
          reached = false;
          continue;
        }
        if (slave.error_flag != 0) {
          log_al_error(id);
          logging::error(logger_) << "Device " << id << " refused the transition to '" << target_state
                                  << "' (AL state 0x" << std::hex << static_cast<int>(slave.al_state) << std::dec
                                  << ")";
          return TransitionOutcome::Refused;
        }
        const auto state = from_al_state(slave.al_state);
        reached = reached && !has_error_indication(slave.al_state) &&
                  (state == target_state || (or_operational && state == EthercatDeviceState::Operational));
      }
      if (reached) {
        // Reaching the requested state ends an error episode - a recurring error is logged again
        if (device_id != 0) {
          last_acknowledged_al_status_codes_[device_id] = 0;
        }
        return TransitionOutcome::Reached;
      }
      if (HighPrecisionClock::now() >= deadline) {
        return TransitionOutcome::TimedOut;
      }
      std::this_thread::sleep_for(state_poll_interval);
    }
  }

  // Reads back the SYNC0 activation and cycle time the master wrote on the way to SafeOp
  bool verify_sync0(const DeviceId device_id) const
  {
    const auto read_back = [&](const RegisterAddress address, const char* name, std::span<uint8_t> data) {
      for (int attempt = 0; attempt < 3; attempt++) {
        if (read_register(device_id, address, data)) {
          return true;
        }
      }
      logging::error(logger_) << "Device id " << device_id << ": could not read back " << name;
      return false;
    };
    std::array<uint8_t, 1> sync_activation{};
    if (!read_back(register_dc_sync_activation, "SYNC0 activation (0x0981)", sync_activation)) {
      return false;
    }
    if (sync_activation[0] != (dc_assign_activate_sync0 >> 8)) {
      logging::error(logger_) << "Device id " << device_id << ": SYNC0 activation is 0x" << std::hex
                              << static_cast<int>(sync_activation[0]) << std::dec << ", expected 0x03";
      return false;
    }
    std::array<uint8_t, 4> raw{};
    if (!read_back(register_dc_sync0_cycle_time, "SYNC0 cycle time (0x09A0)", raw)) {
      return false;
    }
    const uint32_t cycle_time = raw[0] | (raw[1] << 8) | (raw[2] << 16) | (static_cast<uint32_t>(raw[3]) << 24);
    if (cycle_time != static_cast<uint32_t>(params_.cycle_time.count())) {
      logging::error(logger_) << "Device id " << device_id << ": SYNC0 cycle time is " << cycle_time << " ns, expected "
                              << params_.cycle_time.count() << " ns";
      return false;
    }
    return true;
  }

  // Logs the AL Status Code of a device with the Error Flag - only when it changes, the master acknowledges it
  void log_al_error(const DeviceId device_id)
  {
    std::array<uint8_t, 2> raw{};
    const bool known = requests_served() && read_register(device_id, register_al_status_code, raw);
    const auto al_status_code = known ? static_cast<uint16_t>(raw[0] | (raw[1] << 8)) : uint16_t{ 0 };
    if (last_acknowledged_al_status_codes_[device_id] == al_status_code && al_status_code != 0) {
      return;
    }
    last_acknowledged_al_status_codes_[device_id] = al_status_code;
    logging::warning(logger_) << "Device " << device_id << " reports the AL error '"
                              << (known ? al_status_code_to_string(al_status_code) : "unknown")
                              << "' - the master acknowledges it";
  }

  bool is_mailbox_polling_enabled() const
  {
    return is_diagnostics_enabled(params_.diagnostics.mailbox_diagnostics) &&
           params_.diagnostics.mailbox_poll_interval > std::chrono::milliseconds{ 0 };
  }

  // Pops the emergencies the master collected for every device. Call with mailbox_mutex_ held
  void drain_emergencies()
  {
    std::shared_lock<std::shared_mutex> configuration_lock(configuration_mutex_);
    for (DeviceId id = 1; id < slaves_.size(); id++) {
      auto* config = slaves_[id].config;
      if (config == nullptr || (slaves_[id].mailbox_protocols & EC_MBOX_COE) == 0) {
        continue;
      }
      std::array<uint8_t, EC_COE_EMERGENCY_MSG_SIZE> message{};
      for (std::size_t i = 0; i < emergency_ring_size && ecrt_slave_config_emerg_pop(config, message.data()) == 0;
           i++) {
        report_unsolicited_event(make_emergency_event(id, std::span<const uint8_t, 8>(message)));
      }
      if (const int overruns = ecrt_slave_config_emerg_overruns(config); overruns > last_emergency_overruns_[id]) {
        std::lock_guard<std::mutex> lock(mailbox_status_mutex_);
        mailbox_status_.events_dropped += static_cast<uint64_t>(overruns - last_emergency_overruns_[id]);
        last_emergency_overruns_[id] = overruns;
      }
    }
  }

  bool internal_service_update()
  {
    ec_master_state_t master_state{};
    if (master_ != nullptr && ecrt_master_state(master_, &master_state) == 0) {
      std::lock_guard<std::mutex> lock(diagnostics_mutex_);
      latest_diagnostics_.bus.link_up = master_state.link_up != 0;
    }

    if (std::unique_lock<std::mutex> lock(mailbox_mutex_, std::try_to_lock); lock.owns_lock()) {
      const auto now = HighPrecisionClock::now();
      if (is_mailbox_polling_enabled() &&
          (!last_mailbox_poll_tp_ || now - *last_mailbox_poll_tp_ >= params_.diagnostics.mailbox_poll_interval)) {
        last_mailbox_poll_tp_ = now;
        drain_emergencies();
      }
    }

    // First thing after startup is to bring the devices into operational state
    if (get_bus_state() == BusState::Activated) {
      if (!activation_start_tp_) {
        activation_start_tp_ = HighPrecisionClock::now();
      }
      // timeout == 0 -> disable timeout
      if (params_.timeout_transition_operational > std::chrono::milliseconds{ 0 } &&
          (HighPrecisionClock::now() - activation_start_tp_.value()) > params_.timeout_transition_operational) {
        logging::fatal(logger_) << "Failed to put all devices into state 'Operational' within time. Aborting";
        // keep devices_: the RT thread may still use it
        shutdown(true);
        throw BackendError("Could not bring all devices into state 'Operational' within the given timeframe",
                           Backend::Etherlab);
      }

      // The master requests Operational itself, a device whose configuration failed is requested again
      bool all_in_operational = true;
      for (DeviceId id = 1; id < slaves_.size(); id++) {
        ec_ioctl_slave_t slave{};
        if (read_slave(id, slave) < 0) {
          all_in_operational = false;
          continue;
        }
        if (from_al_state(slave.al_state) == EthercatDeviceState::Operational) {
          continue;
        }
        all_in_operational = false;
        if (has_error_indication(slave.al_state)) {
          log_al_error(id);
        }
        if (slave.error_flag != 0) {
          request_device_state(id, al_state_op);
        }
      }

      if (all_in_operational) {
        {
          // Reaching Operational ends the error episodes of the activation - a recurring error is logged again
          std::lock_guard<std::mutex> lock(state_mutex_);
          std::fill(last_acknowledged_al_status_codes_.begin(), last_acknowledged_al_status_codes_.end(), 0);
        }
        update_bus_state(BusState::Operational);
      }

      return true;
    } else {
      // If the bus is in operational state we can perform bus diagnostics in the background
      // but this has a timing impact, so it only runs every esc_diagnostics_interval
      if (is_diagnostics_enabled(params_.diagnostics.esc_diagnostics) && esc_diagnostics_due()) {
        update_device_status();
        if (is_diagnostics_enabled(params_.diagnostics.esc_port_diagnostics)) {
          update_port_diagnostics();
        }
      }
    }
    return is_diagnostics_enabled(params_.diagnostics.mailbox_diagnostics) ||
           is_diagnostics_enabled(params_.diagnostics.esc_diagnostics) ||
           is_diagnostics_enabled(params_.diagnostics.esc_port_diagnostics);
  }

  // Service thread: true if esc_diagnostics_interval has passed since the last time this returned true
  bool esc_diagnostics_due()
  {
    const auto now = HighPrecisionClock::now();
    if (last_esc_diagnostics_tp_ && now - *last_esc_diagnostics_tp_ < params_.diagnostics.esc_diagnostics_interval) {
      return false;
    }
    last_esc_diagnostics_tp_ = now;
    return true;
  }

  // RT thread: counts the cycle in lock free counters, diagnostics() puts them into the snapshot
  void count_pdo_frame(const bool valid, const bool frame_lost)
  {
    frames_sent_.fetch_add(1, std::memory_order_relaxed);
    if (frame_lost) {
      // No device answered
      frames_lost_.fetch_add(1, std::memory_order_relaxed);
    } else if (!valid) {
      // A device did not answer
      wkc_mismatches_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  // The AL Status of every device as the master reads it, outside the RT thread unlike SOEM
  void update_device_status()
  {
    std::vector<ESCStatus> status(slaves_.size() - 1);
    const bool registers_readable = requests_served();
    for (DeviceId id = 1; id < slaves_.size(); id++) {
      auto& device = status[id - 1U];
      device.position = id;
      ec_ioctl_slave_t slave{};
      if (read_slave(id, slave) < 0) {
        continue;
      }
      device.state = from_al_state(slave.al_state);
      device.error_indication = has_error_indication(slave.al_state);
      std::array<uint8_t, 2> raw{};
      if (device.error_indication && registers_readable && read_register(id, register_al_status_code, raw)) {
        device.al_status_code = static_cast<uint16_t>(raw[0] | (raw[1] << 8));
      }
      device.online = true;
      std::shared_lock<std::shared_mutex> configuration_lock(configuration_mutex_);
      if (slaves_[id].config != nullptr) {
        ec_slave_config_state_t config_state{};
        device.online = ecrt_slave_config_state(slaves_[id].config, &config_state) == 0 && config_state.online != 0;
      }
    }

    std::lock_guard<std::mutex> lock(diagnostics_mutex_);
    for (std::size_t i = 0; i < status.size(); i++) {
      auto& slave = latest_diagnostics_.slaves[i];
      slave.position = status[i].position;
      slave.state = status[i].state;
      slave.error_indication = status[i].error_indication;
      slave.al_status_code = status[i].al_status_code;
      slave.online = status[i].online;
    }
  }

  void update_port_diagnostics()
  {
    if (!requests_served()) {
      return;
    }
    // in round robin
    if (current_selected_diagnostics_slave_ >= slaves_.size() - 1) {
      current_selected_diagnostics_slave_ = 0;
    }
    const auto device_id = static_cast<DeviceId>(current_selected_diagnostics_slave_ + 1);

    // Slow (one request per register through the master), no lock held
    std::array<uint8_t, 2> dl_status{};
    std::array<uint8_t, 8> rx_err{};
    std::array<uint8_t, 4> lost_link{};
    read_register(device_id, register_dl_status, dl_status);
    read_register(device_id, register_rx_error_counter, rx_err);
    read_register(device_id, register_lost_link_counter, lost_link);
    const auto dl = static_cast<uint16_t>(dl_status[0] | (dl_status[1] << 8));

    // DC devices only: raw System Time Difference (see ESCStatus::dc_system_time_difference)
    std::array<uint8_t, 4> time_difference{};
    const auto& slave = slaves_[device_id];
    const bool time_difference_read = slave.info.has_dc && slave.has_dc_system_time &&
                                      read_register(device_id, register_dc_system_time_difference, time_difference);

    std::array<ESCPortHealth, 4> ports{};
    for (std::size_t p = 0; p < 4; ++p) {
      // Physical link bits per port sit at bits 4-7 of DL Status
      ports[p].link_up = (dl & (1U << (4 + p))) != 0;
      ports[p].invalid_frames = rx_err[p * 2];
      ports[p].rx_errors = rx_err[p * 2 + 1];
      ports[p].lost_links = lost_link[p];
    }

    {
      std::lock_guard<std::mutex> lock(diagnostics_mutex_);
      latest_diagnostics_.slaves[current_selected_diagnostics_slave_].ports = ports;
      latest_diagnostics_.slaves[current_selected_diagnostics_slave_].ports_update_timestamp =
          HighPrecisionClock::now();
      if (time_difference_read) {
        latest_diagnostics_.slaves[current_selected_diagnostics_slave_].dc_system_time_difference =
            static_cast<uint32_t>(time_difference[0]) | static_cast<uint32_t>(time_difference[1]) << 8 |
            static_cast<uint32_t>(time_difference[2]) << 16 | static_cast<uint32_t>(time_difference[3]) << 24;
      }
    }
    current_selected_diagnostics_slave_ += 1;
  }

  /// Reports an event nobody receives as an access result and keeps it for pop_mailbox_events()
  void report_unsolicited_event(MailboxEvent ev)
  {
    report_mailbox_event(ev);
    std::lock_guard<std::mutex> lock(mailbox_status_mutex_);
    if (unsolicited_events_.size() == max_unsolicited_events) {
      unsolicited_events_.erase(unsolicited_events_.begin());
      mailbox_status_.events_dropped += 1;
    }
    unsolicited_events_.push_back(std::move(ev));
  }

  void report_mailbox_event(const MailboxEvent& ev)
  {
    {
      std::lock_guard<std::mutex> lock(mailbox_status_mutex_);
      switch (ev.kind) {
        case MailboxEventKind::Emergency:
          mailbox_status_.emergencies += 1;
          break;
        case MailboxEventKind::Timeout:
          mailbox_status_.timeouts += 1;
          break;
        case MailboxEventKind::Unknown:
        case MailboxEventKind::Abort:
        case MailboxEventKind::ProtocolViolation:
        case MailboxEventKind::MailboxLayerError:
        case MailboxEventKind::BufferTooSmall:
        case MailboxEventKind::NotFound:
          mailbox_status_.aborts += 1;
          break;
      }
    }

    if (!is_diagnostics_enabled(params_.diagnostics.mailbox_diagnostics)) {
      return;
    }
    // Emergencies are the one kind no result struct carries, so log them at Basic;
    // the rest only under Tracing.
    const bool always_log = ev.kind == MailboxEventKind::Emergency;
    if (!always_log && params_.diagnostics.mailbox_diagnostics != DiagnosticsLevel::Tracing) {
      return;
    }

    auto&& sink = (ev.severity == MailboxEventSeverity::Info) ? logging::info(logger_) : logging::warning(logger_);
    sink << "Mailbox event (device " << ev.device_id << ", " << ev.description << ", code 0x" << std::hex << ev.code
         << std::dec << ")";
  }

  static void set_foe_file_name(ec_ioctl_slave_foe_t& io, const std::string& file_name)
  {
    if (file_name.size() >= sizeof(io.file_name)) {
      throw BackendError("FoE file name '" + file_name + "' is longer than the " +
                             std::to_string(sizeof(io.file_name) - 1) + " characters the EtherLab master supports",
                         Backend::Etherlab);
    }
    std::copy(file_name.begin(), file_name.end(), io.file_name);
    io.file_name[file_name.size()] = '\0';
  }
};

std::unique_ptr<EthercatBus::BackendImpl> make_etherlab_backend(const EthercatBus::Parameters& params,
                                                                EthercatBus* owner)
{
  return std::make_unique<EtherlabBackend>(params, owner);
}

}  // namespace duatic::ecat_interface::internal::etherlab
