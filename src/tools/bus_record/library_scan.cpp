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

#include <net/if.h>

#include <cstddef>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <duatic_ecat_interface/ethercat_bus.hpp>
#include <duatic_ecat_interface/exceptions.hpp>

#include "duatic_ecat_interface/internal/tools/bus_record/bus_scan.hpp"

namespace duatic::ecat_interface::internal::bus_record
{
namespace
{
// Text of the library's error for a bus without devices, from src/internal/soem/soem_backend.cpp.
constexpr std::string_view no_devices_text = "No devices found on the bus";
// Text of the library's errors for devices that do not reach INIT or PRE_OP, from src/internal/soem/soem_backend.cpp.
constexpr std::string_view not_ready_text = "did not reach";

/** Shuts the bus down when it goes out of scope; a failure of the shutdown is not reported. */
class BusShutdown
{
public:
  explicit BusShutdown(EthercatBus& bus) : bus_(bus)
  {
  }

  BusShutdown(const BusShutdown&) = delete;
  BusShutdown& operator=(const BusShutdown&) = delete;

  ~BusShutdown()
  {
    try {
      bus_.shutdown();
    } catch (const std::exception&) {
    }
  }

private:
  EthercatBus& bus_;
};

/** Reads a string object cleaned by printable_or_empty; nullopt when the read fails or throws. */
auto read_text(EthercatBus& bus, const DeviceId id, const ObjectAddress& object) -> std::optional<std::string>
{
  try {
    const auto value = bus.sdo_read<std::string>(id, object.index, object.sub_index);
    if (!value.has_value()) {
      return std::nullopt;
    }
    return printable_or_empty(*value);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}
}  // namespace

auto scan_with_library(const std::string& bus_name) -> std::vector<Device>
{
  if (if_nametoindex(bus_name.c_str()) == 0) {
    throw BusScanError("no such interface");
  }

  EthercatBus bus(EthercatBus::Parameters{ .interface = bus_name });
  const BusShutdown shutdown_on_exit(bus);

  try {
    bus.initialize();
  } catch (const BackendError& error) {
    // The plain message, without the backend in front and the error code behind.
    const std::string text = error.std::runtime_error::what();
    if (text.find(no_devices_text) != std::string::npos) {
      return {};
    }
    if (text.find(not_ready_text) != std::string::npos) {
      throw BusNotReadyError(text);
    }
    throw BusScanError(text);
  } catch (const std::exception& error) {
    throw BusScanError(error.what());
  }

  std::vector<DeviceInfo> infos;
  try {
    infos = bus.scan();
  } catch (const BackendError& error) {
    throw BusScanError(error.std::runtime_error::what());
  } catch (const std::exception& error) {
    throw BusScanError(error.what());
  }

  std::vector<Device> devices;
  for (std::size_t i = 0; i < infos.size(); ++i) {
    const auto& info = infos[i];
    if (info.id != i + 1) {
      throw BusScanError("the devices are not at positions 1 to " + std::to_string(infos.size()));
    }
    Device device;
    device.position = info.id;
    device.name = printable_or_empty(info.name);
    device.vendor_id = info.vendor_id;
    device.product_code = info.product_id;
    device.revision = info.revision;

    const auto serial = read_text(bus, info.id, serial_object);
    if (serial && !serial->empty()) {
      device.drive = DriveIdentity{ read_text(bus, info.id, type_object).value_or(""),
                                    read_text(bus, info.id, model_object).value_or(""), *serial };
    }
    devices.push_back(std::move(device));
  }
  return devices;
}
}  // namespace duatic::ecat_interface::internal::bus_record
