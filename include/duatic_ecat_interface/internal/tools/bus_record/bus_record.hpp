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
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace duatic::ecat_interface::internal::bus_record
{
/** @brief Identity a drive reported about itself. */
struct DriveIdentity
{
  /** @brief Type the drive reports, from its type object. */
  std::string type;
  /** @brief Model the drive reports, from its device name object. */
  std::string model;
  /** @brief Serial number; never empty in a record. */
  std::string serial;
};

/** @brief One device of a bus as it is recorded. */
struct Device
{
  /** @brief Position on the bus, counted from 1. */
  std::uint16_t position{};
  /** @brief Name the device reports; empty when it holds bytes that do not print. */
  std::string name;
  /** @brief EtherCAT vendor id from the device's identity object. */
  std::uint32_t vendor_id{};
  /** @brief Product code from the device's identity object. */
  std::uint32_t product_code{};
  /** @brief Revision number from the device's identity object. */
  std::uint32_t revision{};
  /** @brief Set for a device that gave a serial. */
  std::optional<DriveIdentity> drive;
};

/** @brief Version of the record file that this tool reads and writes. */
inline constexpr int record_format = 1;

/** @brief Which device sits at which position of a bus. */
struct BusRecord
{
  /** @brief Version of the file layout, see record_format. */
  int format{ record_format };
  /** @brief Name of the network interface the bus hangs on. */
  std::string bus;
  /** @brief UTC time the record was written, as ISO 8601. */
  std::string written;
  /** @brief Devices at positions 1 to N, in that order. */
  std::vector<Device> devices;
};

/** @brief A record file that cannot be read or written; the message starts with the file's path and a colon. */
class RecordError : public std::runtime_error
{
  using std::runtime_error::runtime_error;
};

/**
 * @brief Formats an id as 0x and eight lower-case hex digits.
 * @param id The id.
 * @return The text of the id.
 */
auto hex_id(std::uint32_t id) -> std::string;

/**
 * @brief Where the record of a bus is kept by default.
 * @param bus Name of the network interface.
 * @return /srv/duatic/ecat/<bus>.yaml
 */
auto default_record_file(const std::string& bus) -> std::filesystem::path;

/**
 * @brief Reads a record file.
 * @param file Path of the file.
 * @return The record in the file.
 * @throws RecordError if the file is missing, is not a record, has a format below 1 or newer than this tool reads, or
 *         its devices are not at positions 1 to N in that order, or it lists no device, or a drive in it has an empty
 *         serial.
 */
auto read_record(const std::filesystem::path& file) -> BusRecord;

/**
 * @brief Writes a record file; a file it replaces is kept as <file>.previous.
 * @param file Path of the file; its directory must exist.
 * @param record The record to write.
 * @throws RecordError if the file cannot be written or flushed to the disk, with the system's reason; then no file is
 *         left behind.
 */
void write_record(const std::filesystem::path& file, const BusRecord& record);
}  // namespace duatic::ecat_interface::internal::bus_record
