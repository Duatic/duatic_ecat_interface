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
#include <functional>
#include <istream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "duatic_ecat_interface/internal/tools/bus_record/bus_record.hpp"

namespace duatic::ecat_interface::internal::bus_record
{
/** @brief A scan of a bus, or the question whether it may be scanned, failed. */
class BusScanError : public std::runtime_error
{
  using std::runtime_error::runtime_error;
};

/** @brief The bus was opened and devices answered, but not all reached the state a scan needs. */
class BusNotReadyError : public BusScanError
{
  using BusScanError::BusScanError;
};

/** @brief Scans the named bus and gives its devices at positions 1 to N in order; throws BusScanError. */
using BusScan = std::function<std::vector<Device>(const std::string& bus)>;

/**
 * @brief Tells whether the table of packet sockets holds an EtherCAT socket on an interface.
 * @param packet_sockets The table in the form of /proc/net/packet: a header line, then one line per socket.
 * @param interface_index The index of the interface.
 * @return True when a socket of protocol 0x88a4 is bound to the interface or to no interface.
 * @throws BusScanError With the text "/proc/net/packet cannot be read" when the table has no header line or cannot be
 * read to its end.
 */
auto ethercat_socket_open(std::istream& packet_sockets, unsigned interface_index) -> bool;

/**
 * @brief Tells whether another EtherCAT master uses an interface.
 * @param bus The name of the interface.
 * @return True when an EtherCAT socket is open on it; false when it is not, or when the interface does not exist.
 * @throws BusScanError With the text "/proc/net/packet cannot be read" when the table cannot be opened or read.
 */
auto bus_in_use(const std::string& bus) -> bool;

/**
 * @brief Cuts a string that a device gave.
 * @param bytes The bytes the device gave.
 * @return The bytes without the zero bytes and spaces at the end; empty when a byte that is left is not printable
 * (0x20 to 0x7e).
 */
auto printable_or_empty(std::string_view bytes) -> std::string;

/** @brief The address of an object in a device's object dictionary. */
struct ObjectAddress
{
  /** @brief The index of the object. */
  std::uint16_t index;
  /** @brief The sub-index of the object. */
  std::uint8_t sub_index;
};

// The three objects below are those of Duatic's drives.
/** @brief The object that holds the serial of a drive. */
inline constexpr ObjectAddress serial_object{ 0x7072, 0 };
/** @brief The object that holds the type of a drive. */
inline constexpr ObjectAddress type_object{ 0x7077, 1 };
/** @brief The object that holds the model of a drive. */
inline constexpr ObjectAddress model_object{ 0x1008, 0 };

/**
 * @brief Scans the bus through the library.
 * @param bus The name of the interface.
 * @return The devices at positions 1 to N in order.
 * @throws BusNotReadyError When devices answered but did not reach INIT or PRE-OP in time.
 * @throws BusScanError With the text "no such interface" when the interface does not exist, or when the bus cannot be
 * scanned.
 */
auto scan_with_library(const std::string& bus) -> std::vector<Device>;
}  // namespace duatic::ecat_interface::internal::bus_record
