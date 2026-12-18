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
#include <functional>
#include <map>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "duatic_ecat_interface/internal/tools/bus_record/bus_scan.hpp"
#include "duatic_ecat_interface/internal/tools/bus_record/comparison.hpp"

namespace duatic::ecat_interface::internal::bus_record
{
/** @brief What the tool does with a bus. */
enum class Verb : std::uint8_t
{
  /** @brief Scan the bus and write its record. */
  Write,
  /** @brief Compare the bus with its record. */
  Validate,
  /** @brief Bring the record in line with the bus. */
  Update
};

/** @brief A parsed command line. */
struct Command
{
  /** @brief The verb. */
  Verb verb{};
  /** @brief The buses, from --bus and from labels, each once. */
  std::vector<std::string> buses;
  /** @brief The record file of --record; only given with one bus. */
  std::optional<std::filesystem::path> record;
  /** @brief Replace an existing record (write). */
  bool force{ false };
  /** @brief Report a bus in use as not checked instead of as an error (validate). */
  bool pass_when_in_use{ false };
  /** @brief The labels of each bus, by position. */
  std::map<std::string, Labels> labels;
};

/** @brief The command line cannot be used. */
class UsageError : public std::runtime_error
{
  using std::runtime_error::runtime_error;
};

/** @brief What the tool needs from the machine, so that it can be replaced. */
struct Environment
{
  /** @brief Scans a bus. */
  BusScan scan;
  /** @brief Tells whether another EtherCAT master uses a bus; throws BusScanError when it cannot tell. */
  std::function<bool(const std::string&)> in_use;
  /** @brief The current UTC time as ISO 8601. */
  std::function<std::string()> now;
};

/** @brief Exit code: the bus matches its record, or an update was done or was not needed. */
inline constexpr int exit_equal = 0;
/** @brief Exit code: the bus differs from its record, or no device answers. */
inline constexpr int exit_different = 1;
/** @brief Exit code: the bus could not be checked, or the command was refused. */
inline constexpr int exit_cannot_check = 2;

/**
 * @brief Reads the arguments after the program name.
 * @param arguments The verb and its options.
 * @return The command.
 * @throws UsageError when the arguments do not form a command.
 */
auto parse_command_line(const std::vector<std::string>& arguments) -> Command;

/** @brief The three usage lines, each starting with "bus_record " and ending with a line break. */
auto usage() -> std::string;

/**
 * @brief Runs a command on each of its buses.
 * @param command The command.
 * @param environment The scan, the bus-in-use rule and the clock.
 * @param out Receives the results.
 * @param err Receives the errors and the warnings.
 * @return The highest exit code of any bus.
 */
auto run(const Command& command, const Environment& environment, std::ostream& out, std::ostream& err) -> int;
}  // namespace duatic::ecat_interface::internal::bus_record
