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

#include "duatic_ecat_interface/internal/tools/bus_record/command_line.hpp"

#include <algorithm>
#include <exception>
#include <system_error>
#include <utility>

#include <cxxopts.hpp>

namespace duatic::ecat_interface::internal::bus_record
{
namespace
{
constexpr std::size_t max_bus_name_length = 15;

bool is_bus_name(const std::string& name)
{
  return !name.empty() && name.size() <= max_bus_name_length && name.front() != '-' &&
         std::all_of(name.begin(), name.end(), [](char c) {
           return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '.' ||
                  c == '-';
         });
}

std::string checked_bus(const std::string& name)
{
  if (!is_bus_name(name)) {
    throw UsageError("'" + name + "' is not a bus name, expected 1 to 15 of A-Z a-z 0-9 _ . -, not starting with -");
  }
  return name;
}

// Reads <bus>:<position>=<text>; the text is everything after the first '='.
std::pair<std::string, std::pair<std::uint16_t, std::string>> parse_label(const std::string& argument)
{
  const std::string expected = "label '" + argument + "' is not <bus>:<position>=<text>";
  const auto colon = argument.find(':');
  const auto equals = argument.find('=');
  if (colon == std::string::npos || equals == std::string::npos || equals < colon) {
    throw UsageError(expected);
  }
  const std::string position_text = argument.substr(colon + 1, equals - colon - 1);
  const std::string text = argument.substr(equals + 1);
  const bool digits =
      !position_text.empty() && position_text.size() <= 5 &&
      std::all_of(position_text.begin(), position_text.end(), [](char c) { return c >= '0' && c <= '9'; });
  const std::uint32_t position = digits ? static_cast<std::uint32_t>(std::stoul(position_text)) : 0;
  const std::string bus = argument.substr(0, colon);
  if (position < 1 || position > 65535 || text.empty() || !is_bus_name(bus)) {
    throw UsageError(expected);
  }
  return { bus, { static_cast<std::uint16_t>(position), text } };
}

void add_once(std::vector<std::string>& buses, const std::string& bus)
{
  if (std::find(buses.begin(), buses.end(), bus) == buses.end()) {
    buses.push_back(bus);
  }
}

Verb parse_verb(const std::string& name)
{
  if (name == "write") {
    return Verb::Write;
  }
  if (name == "validate") {
    return Verb::Validate;
  }
  if (name == "update") {
    return Verb::Update;
  }
  throw UsageError("'" + name + "' is not a verb, expected write, validate or update");
}

std::string noun(std::size_t count, const std::string& singular)
{
  return std::to_string(count) + " " + singular + (count == 1 ? "" : "s");
}

void line(std::ostream& stream, const std::string& text)
{
  stream << text << std::endl;
}

int cannot_check(std::ostream& err, const std::string& bus, const std::string& reason)
{
  line(err, bus + ": " + reason);
  return exit_cannot_check;
}

// The record of a bus; empty after an error line to err.
std::optional<BusRecord> existing_record(const std::string& bus, const std::filesystem::path& file, std::ostream& err)
{
  std::error_code ignored;
  if (!std::filesystem::exists(file, ignored)) {
    cannot_check(err, bus, "no record at " + file.string());
    return std::nullopt;
  }
  BusRecord record = read_record(file);
  if (record.bus != bus) {
    cannot_check(err, bus, file.string() + " is the record of " + record.bus);
    return std::nullopt;
  }
  return record;
}

int validate_bus(const Command& command, const Environment& environment, const std::string& bus,
                 const std::filesystem::path& file, std::ostream& out, std::ostream& err)
{
  const auto record = existing_record(bus, file, err);
  if (!record) {
    return exit_cannot_check;
  }
  const auto found = environment.scan(bus);
  const auto labels = command.labels.find(bus);
  const Comparison comparison = compare(*record, found, labels == command.labels.end() ? Labels{} : labels->second);

  const bool different = found.empty() || !comparison.differences.empty();
  if (!different) {
    line(out, bus + ": matches " + file.string() +
                  (comparison.warnings.empty() ? "" : ", with " + noun(comparison.warnings.size(), "warning")));
  } else {
    line(out, bus + ": " + noun(comparison.differences.size(), "difference") + " from " + file.string());
    for (const auto& difference : comparison.differences) {
      line(out, difference);
    }
    if (found.empty()) {
      line(out, "run ecat_ports " + bus + " to see the ports");
    }
  }
  for (const auto& warning : comparison.warnings) {
    line(err, "warning: " + warning);
  }
  if (!different && !comparison.warnings.empty()) {
    line(out, "bus_record update --bus " + bus + (command.record ? " --record " + file.string() : "") +
                  " brings the record up to date");
  }
  return different ? exit_different : exit_equal;
}

// "1, 3 and 5" for the positions 1, 3 and 5.
std::string positions_list(const std::vector<std::uint16_t>& positions)
{
  std::string text;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    text += (i == 0 ? "" : (i + 1 == positions.size() ? " and " : ", ")) + std::to_string(positions[i]);
  }
  return text;
}

int write_bus(const Command& command, const Environment& environment, const std::string& bus,
              const std::filesystem::path& file, std::ostream& out, std::ostream& err)
{
  std::error_code ignored;
  if (std::filesystem::exists(file, ignored) && !command.force) {
    return cannot_check(err, bus, file.string() + " exists, use --force to replace it");
  }
  auto found = environment.scan(bus);
  if (found.empty()) {
    line(err, bus + ": no device answers, nothing written");
    line(err, "run ecat_ports " + bus + " to see the ports");
    return exit_different;
  }
  std::sort(found.begin(), found.end(), [](const Device& a, const Device& b) { return a.position < b.position; });
  write_record(file, BusRecord{ record_format, bus, environment.now(), found });

  const auto drives = static_cast<std::size_t>(
      std::count_if(found.begin(), found.end(), [](const Device& device) { return device.drive.has_value(); }));
  line(out, bus + ": " + noun(found.size(), "device") + ", " + noun(drives, "drive") + ", written to " + file.string());

  std::vector<std::pair<std::string, std::vector<std::uint16_t>>> by_serial;
  for (const auto& device : found) {
    if (!device.drive) {
      line(out, "position " + std::to_string(device.position) + ": no serial, compared by vendor and product only");
      continue;
    }
    auto same = std::find_if(by_serial.begin(), by_serial.end(),
                             [&device](const auto& entry) { return entry.first == device.drive->serial; });
    if (same == by_serial.end()) {
      by_serial.push_back({ device.drive->serial, { device.position } });
    } else {
      same->second.push_back(device.position);
    }
  }
  for (const auto& [serial, positions] : by_serial) {
    if (positions.size() > 1) {
      line(out, "positions " + positions_list(positions) + " give the same serial " + serial);
    }
  }
  return exit_equal;
}

int update_bus(const Environment& environment, const std::string& bus, const std::filesystem::path& file,
               std::ostream& out, std::ostream& err)
{
  const auto record = existing_record(bus, file, err);
  if (!record) {
    return exit_cannot_check;
  }
  const auto found = environment.scan(bus);
  Update update = update_of(*record, found);
  if (!update.refusals.empty()) {
    line(err, bus + ": not updated");
    for (const auto& refusal : update.refusals) {
      line(err, refusal);
    }
    if (found.empty()) {
      line(err, "run ecat_ports " + bus + " to see the ports");
    }
    return exit_cannot_check;
  }
  if (update.changes.empty()) {
    line(out, bus + ": nothing to update");
    return exit_equal;
  }
  update.record.written = environment.now();
  write_record(file, update.record);
  line(out, bus + ": " + noun(update.changes.size(), "change") + " written to " + file.string());
  for (const auto& change : update.changes) {
    line(out, change);
  }
  return exit_equal;
}

int run_bus(const Command& command, const Environment& environment, const std::string& bus, std::ostream& out,
            std::ostream& err)
{
  const std::filesystem::path file = command.record.value_or(default_record_file(bus));
  try {
    if (environment.in_use(bus)) {
      if (command.verb == Verb::Validate && command.pass_when_in_use) {
        line(out, bus + ": in use by another EtherCAT master, not checked");
        return exit_equal;
      }
      return cannot_check(err, bus, "in use by another EtherCAT master");
    }
    switch (command.verb) {
      case Verb::Write:
        return write_bus(command, environment, bus, file, out, err);
      case Verb::Update:
        return update_bus(environment, bus, file, out, err);
      case Verb::Validate:
        break;
    }
    return validate_bus(command, environment, bus, file, out, err);
  } catch (const RecordError& error) {
    return cannot_check(err, bus, error.what());
  } catch (const BusNotReadyError& error) {
    line(err, bus + ": " + error.what());
    // Devices still coming up are a difference for write and validate; an update that cannot see the bus refuses.
    return command.verb == Verb::Update ? exit_cannot_check : exit_different;
  } catch (const BusScanError& error) {
    return cannot_check(err, bus, error.what());
  }
}
}  // namespace

auto usage() -> std::string
{
  return "bus_record write --bus <interface> [--record <file>] [--force]\n"
         "bus_record update --bus <interface> [--record <file>]\n"
         "bus_record validate [--bus <interface>]... [--record <file>] [--label <bus>:<position>=<text>]... "
         "[--pass-when-in-use]\n";
}

auto parse_command_line(const std::vector<std::string>& arguments) -> Command
{
  cxxopts::Options options("bus_record");
  // clang-format off
  options.add_options()
    ("bus", "", cxxopts::value<std::string>())
    ("record", "", cxxopts::value<std::string>())
    ("label", "", cxxopts::value<std::string>())
    ("force", "")
    ("pass-when-in-use", "");
  // clang-format on

  if (arguments.empty()) {
    throw UsageError("no verb given, expected write, validate or update");
  }
  Command command;
  command.verb = parse_verb(arguments.front());
  for (const auto& argument : arguments) {
    if (argument.rfind("--force=", 0) == 0 || argument.rfind("--pass-when-in-use=", 0) == 0) {
      throw UsageError("'" + argument + "' is a flag and takes no value");
    }
  }

  std::vector<const char*> argv{ "bus_record" };
  for (std::size_t i = 1; i < arguments.size(); ++i) {
    argv.push_back(arguments[i].c_str());
  }
  cxxopts::ParseResult parsed;
  try {
    parsed = options.parse(static_cast<int>(argv.size()), argv.data());
  } catch (const std::exception& error) {
    throw UsageError(error.what());
  }
  if (!parsed.unmatched().empty()) {
    throw UsageError("unexpected argument '" + parsed.unmatched().front() + "'");
  }

  command.force = parsed.count("force") > 0;
  command.pass_when_in_use = parsed.count("pass-when-in-use") > 0;
  if (parsed.count("record") > 0) {
    const auto record = parsed["record"].as<std::string>();
    if (record.empty() || record.rfind("--", 0) == 0) {
      throw UsageError("--record takes a path, not '" + record + "'");
    }
    command.record = std::filesystem::path(record);
  }
  // Each occurrence in order; a value keeps any comma it holds.
  for (const auto& argument : parsed.arguments()) {
    if (argument.key() == "bus") {
      add_once(command.buses, checked_bus(argument.value()));
    }
  }
  for (const auto& argument : parsed.arguments()) {
    if (argument.key() == "label") {
      const auto [bus, label] = parse_label(argument.value());
      command.labels[bus][label.first] = label.second;
      add_once(command.buses, bus);
    }
  }

  const char* const verb_name =
      command.verb == Verb::Write ? "write" : (command.verb == Verb::Update ? "update" : "validate");
  if (command.force && command.verb != Verb::Write) {
    throw UsageError(std::string("--force is only for write, not ") + verb_name);
  }
  if (command.pass_when_in_use && command.verb != Verb::Validate) {
    throw UsageError(std::string("--pass-when-in-use is only for validate, not ") + verb_name);
  }
  if (!command.labels.empty() && command.verb != Verb::Validate) {
    throw UsageError(std::string("--label is only for validate, not ") + verb_name);
  }
  if (command.verb == Verb::Validate ? command.buses.empty() : command.buses.size() != 1) {
    throw UsageError(command.verb == Verb::Validate ? "validate needs a bus: give --bus or --label" :
                                                      std::string(verb_name) + " needs exactly one --bus");
  }
  if (command.record && command.buses.size() != 1) {
    throw UsageError("--record names the file of one bus, but " + std::to_string(command.buses.size()) +
                     " buses are given");
  }
  return command;
}

auto run(const Command& command, const Environment& environment, std::ostream& out, std::ostream& err) -> int
{
  if (command.buses.empty()) {
    return exit_cannot_check;
  }
  int code = exit_equal;
  for (const auto& bus : command.buses) {
    code = std::max(code, run_bus(command, environment, bus, out, err));
  }
  return code;
}
}  // namespace duatic::ecat_interface::internal::bus_record
