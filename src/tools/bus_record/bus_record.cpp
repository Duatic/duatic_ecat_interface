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

#include "duatic_ecat_interface/internal/tools/bus_record/bus_record.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <cerrno>
#include <cstring>
#include <exception>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <system_error>

namespace duatic::ecat_interface::internal::bus_record
{
namespace
{
RecordError record_error(const std::filesystem::path& file, const std::string& reason)
{
  return RecordError(file.string() + ": " + reason);
}

YAML::Node required(const YAML::Node& map, const std::string& key, const std::filesystem::path& file)
{
  const auto value = map[key];
  if (!value) {
    throw record_error(file, "missing '" + key + "'");
  }
  return value;
}

template <typename T>
T required_as(const YAML::Node& map, const std::string& key, const std::filesystem::path& file)
{
  try {
    return required(map, key, file).as<T>();
  } catch (const YAML::BadConversion&) {
    throw record_error(file, "'" + key + "' is not valid");
  }
}

DriveIdentity read_drive(const YAML::Node& node, const std::filesystem::path& file)
{
  return DriveIdentity{ required_as<std::string>(node, "type", file), required_as<std::string>(node, "model", file),
                        required_as<std::string>(node, "serial", file) };
}

Device read_device(const YAML::Node& node, const std::filesystem::path& file)
{
  if (!node.IsMap()) {
    throw record_error(file, "a device is not a map");
  }
  Device device;
  device.position = required_as<std::uint16_t>(node, "position", file);
  device.name = required_as<std::string>(node, "name", file);
  device.vendor_id = required_as<std::uint32_t>(node, "vendor_id", file);
  device.product_code = required_as<std::uint32_t>(node, "product_code", file);
  device.revision = required_as<std::uint32_t>(node, "revision", file);
  if (node["drive"]) {
    device.drive = read_drive(node["drive"], file);
    if (device.drive->serial.empty()) {
      throw record_error(file, "position " + std::to_string(device.position) + " has a drive without a serial");
    }
  }
  return device;
}

BusRecord parse_record(const YAML::Node& root, const std::filesystem::path& file)
{
  if (!root.IsMap()) {
    throw record_error(file, "not a bus record");
  }
  BusRecord record;
  record.format = required_as<int>(root, "format", file);
  if (record.format < 1) {
    throw record_error(file, "format " + std::to_string(record.format) + " is not a format of this tool");
  }
  if (record.format > record_format) {
    throw record_error(file, "format " + std::to_string(record.format) + " is newer than this tool reads (" +
                                 std::to_string(record_format) + ")");
  }
  record.bus = required_as<std::string>(root, "bus", file);
  const auto devices = required(root, "devices", file);
  if (!devices.IsSequence()) {
    throw record_error(file, "'devices' is not a list");
  }
  for (const auto& device : devices) {
    record.devices.push_back(read_device(device, file));
    const auto expected = record.devices.size();
    if (record.devices.back().position != expected) {
      throw record_error(file, "position " + std::to_string(record.devices.back().position) + " where " +
                                   std::to_string(expected) + " was expected");
    }
  }
  if (record.devices.empty()) {
    throw record_error(file, "lists no device");
  }
  record.written = required_as<std::string>(root, "written", file);
  return record;
}

std::string emit_record(const BusRecord& record)
{
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "format" << YAML::Value << record.format;
  out << YAML::Key << "bus" << YAML::Value << record.bus;
  out << YAML::Key << "written" << YAML::Value << record.written;
  out << YAML::Key << "devices" << YAML::Value << YAML::BeginSeq;
  for (const auto& device : record.devices) {
    out << YAML::BeginMap;
    out << YAML::Key << "position" << YAML::Value << device.position;
    out << YAML::Key << "name" << YAML::Value << device.name;
    out << YAML::Key << "vendor_id" << YAML::Value << hex_id(device.vendor_id);
    out << YAML::Key << "product_code" << YAML::Value << hex_id(device.product_code);
    out << YAML::Key << "revision" << YAML::Value << hex_id(device.revision);
    if (device.drive) {
      out << YAML::Key << "drive" << YAML::Value << YAML::BeginMap;
      out << YAML::Key << "type" << YAML::Value << device.drive->type;
      out << YAML::Key << "model" << YAML::Value << device.drive->model;
      out << YAML::Key << "serial" << YAML::Value << device.drive->serial;
      out << YAML::EndMap;
    }
    out << YAML::EndMap;
  }
  out << YAML::EndSeq << YAML::EndMap;
  return std::string(out.c_str()) + "\n";
}

std::filesystem::path with_suffix(std::filesystem::path file, const std::string& suffix)
{
  file += suffix;
  return file;
}

// The system's text of why a file opened with the flags cannot be flushed to the disk; nullopt when it was flushed.
std::optional<std::string> sync_error(const std::filesystem::path& path, int flags)
{
  const int descriptor = ::open(path.c_str(), flags | O_CLOEXEC);
  if (descriptor < 0) {
    return std::strerror(errno);
  }
  std::optional<std::string> reason;
  if (::fsync(descriptor) != 0) {
    reason = std::strerror(errno);
  }
  ::close(descriptor);
  return reason;
}
}  // namespace

auto hex_id(std::uint32_t id) -> std::string
{
  std::ostringstream text;
  text << "0x" << std::hex << std::setw(8) << std::setfill('0') << id;
  return text.str();
}

auto default_record_file(const std::string& bus) -> std::filesystem::path
{
  return std::filesystem::path("/srv/duatic/ecat") / (bus + ".yaml");
}

auto read_record(const std::filesystem::path& file) -> BusRecord
{
  std::ifstream in(file);
  if (!in) {
    throw record_error(file, "cannot be opened");
  }
  try {
    return parse_record(YAML::Load(in), file);
  } catch (const RecordError&) {
    throw;
  } catch (const std::exception& error) {
    // A YAML error's what() names the line and the column.
    throw record_error(file, error.what());
  }
}

void write_record(const std::filesystem::path& file, const BusRecord& record)
{
  const auto text = emit_record(record);
  const auto temporary = with_suffix(file, ".tmp");
  {
    std::ofstream out(temporary, std::ios::trunc);
    if (out) {
      out << text;
      out.flush();
    }
    if (!out) {
      const std::string reason = std::strerror(errno);
      std::error_code ignored;
      std::filesystem::remove(temporary, ignored);
      throw record_error(file, "cannot be written: " + reason);
    }
  }
  if (const auto reason = sync_error(temporary, O_WRONLY)) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    throw record_error(file, "cannot be written: " + *reason);
  }
  std::error_code error;
  if (std::filesystem::exists(file, error)) {
    const auto previous = with_suffix(file, ".previous");
    // A previous record of another account cannot be overwritten, but it can be removed.
    std::filesystem::remove(previous, error);
    if (!error) {
      std::filesystem::copy_file(file, previous, std::filesystem::copy_options::overwrite_existing, error);
    }
  }
  if (!error) {
    std::filesystem::rename(temporary, file, error);
  }
  if (error) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    throw record_error(file, "cannot be replaced: " + error.message());
  }
  const auto directory = file.has_parent_path() ? file.parent_path() : std::filesystem::path(".");
  // The record is in place either way; a directory that cannot be flushed is not an error.
  sync_error(directory, O_RDONLY | O_DIRECTORY);
}
}  // namespace duatic::ecat_interface::internal::bus_record
