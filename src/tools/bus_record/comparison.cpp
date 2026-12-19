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

#include "duatic_ecat_interface/internal/tools/bus_record/comparison.hpp"

namespace duatic::ecat_interface::internal::bus_record
{
namespace
{
std::string vendor_and_product(const Device& device)
{
  return "vendor " + hex_id(device.vendor_id) + " product " + hex_id(device.product_code);
}

bool same_product(const Device& a, const Device& b)
{
  return a.vendor_id == b.vendor_id && a.product_code == b.product_code;
}

// The device of a bus at a position, or null.
const Device* at_position(const std::vector<Device>& devices, std::uint16_t position)
{
  for (const auto& device : devices) {
    if (device.position == position) {
      return &device;
    }
  }
  return nullptr;
}

// The device of a bus that has a serial, or null.
const Device* with_serial(const std::vector<Device>& devices, const std::string& serial)
{
  for (const auto& device : devices) {
    if (device.drive && device.drive->serial == serial) {
      return &device;
    }
  }
  return nullptr;
}

// The lowest position that recorded the serial and no longer gives it, unless the serial is recorded at the given
// device; null when the serial has not moved.
const Device* left_serial(const std::vector<Device>& recorded, const std::vector<Device>& found, const Device& at,
                          const std::string& serial)
{
  if (at.drive && at.drive->serial == serial) {
    return nullptr;
  }
  for (const auto& device : recorded) {
    if (!device.drive || device.drive->serial != serial) {
      continue;
    }
    const Device* now = at_position(found, device.position);
    if (now == nullptr || !now->drive || now->drive->serial != serial) {
      return &device;
    }
  }
  return nullptr;
}

std::string label_of(const Labels& labels, std::uint16_t position)
{
  const auto label = labels.find(position);
  return label == labels.end() ? "" : " (" + label->second + ")";
}

// A field of a device that differs between the found and the recorded one.
struct FieldChange
{
  std::string name;
  std::string found;
  std::string recorded;
};

// The name, revision, type and model that differ, in that order; type and model only where both have a drive.
std::vector<FieldChange> field_changes(const Device& recorded, const Device& found)
{
  std::vector<FieldChange> changes;
  if (found.name != recorded.name) {
    changes.push_back({ "name", found.name, recorded.name });
  }
  if (found.revision != recorded.revision) {
    changes.push_back({ "revision", hex_id(found.revision), hex_id(recorded.revision) });
  }
  if (found.drive && recorded.drive) {
    if (found.drive->type != recorded.drive->type) {
      changes.push_back({ "type", found.drive->type, recorded.drive->type });
    }
    if (found.drive->model != recorded.drive->model) {
      changes.push_back({ "model", found.drive->model, recorded.drive->model });
    }
  }
  return changes;
}

std::string count_line(std::size_t found, std::size_t recorded)
{
  return std::to_string(found) + (found == 1 ? " device answers, " : " devices answer, ") + std::to_string(recorded) +
         " recorded";
}
}  // namespace

auto compare(const BusRecord& record, const std::vector<Device>& found, const Labels& labels) -> Comparison
{
  Comparison comparison;
  if (found.size() != record.devices.size()) {
    comparison.differences.push_back(count_line(found.size(), record.devices.size()));
  }

  std::map<std::uint16_t, std::string> label_lines;
  for (const auto& [position, text] : labels) {
    const std::string where = "position " + std::to_string(position) + " (" + text + ")";
    if (at_position(found, position) == nullptr) {
      label_lines[position] = where + ": no such device";
      continue;
    }
    const Device* recorded = at_position(record.devices, position);
    if (recorded == nullptr || !recorded->drive) {
      label_lines[position] = where + ": not recorded as a drive";
    }
  }

  for (const auto& recorded : record.devices) {
    const Device* now = at_position(found, recorded.position);
    if (now == nullptr) {
      continue;
    }
    const std::string where = "position " + std::to_string(recorded.position) + label_of(labels, recorded.position);
    const std::string product_line =
        where + ": " + vendor_and_product(*now) + ", recorded " + vendor_and_product(recorded);

    if (recorded.drive) {
      if (!now->drive) {
        comparison.differences.push_back(where + ": serial not readable, recorded " + recorded.drive->serial);
        continue;
      }
      if (now->drive->serial != recorded.drive->serial) {
        std::string line = where + ": serial " + now->drive->serial + ", recorded " + recorded.drive->serial;
        if (const Device* elsewhere = with_serial(record.devices, now->drive->serial)) {
          line += ". " + now->drive->serial + " is recorded at position " + std::to_string(elsewhere->position) +
                  label_of(labels, elsewhere->position);
        }
        comparison.differences.push_back(line);
        continue;
      }
      if (!same_product(*now, recorded)) {
        comparison.warnings.push_back(product_line);
      }
    } else if (!same_product(*now, recorded)) {
      comparison.differences.push_back(product_line);
      continue;
    }
    if (label_lines.count(recorded.position) != 0) {
      continue;
    }
    if (!recorded.drive && now->drive) {
      comparison.warnings.push_back(where + ": serial " + now->drive->serial + ", none recorded");
    }
    for (const auto& change : field_changes(recorded, *now)) {
      comparison.warnings.push_back(where + ": " + change.name + " " + change.found + ", recorded " + change.recorded);
    }
  }

  for (const auto& entry : label_lines) {
    comparison.differences.push_back(entry.second);
  }
  return comparison;
}

auto update_of(const BusRecord& record, const std::vector<Device>& found) -> Update
{
  Update update;
  update.record = record;
  if (found.size() != record.devices.size()) {
    update.refusals.push_back(count_line(found.size(), record.devices.size()));
  }

  for (const auto& recorded : record.devices) {
    const Device* now = at_position(found, recorded.position);
    if (now == nullptr) {
      continue;
    }
    const std::string where = "position " + std::to_string(recorded.position);
    if (recorded.drive && !now->drive) {
      update.refusals.push_back(where + ": serial not readable, recorded " + recorded.drive->serial);
    } else if (now->drive) {
      const Device* left = left_serial(record.devices, found, recorded, now->drive->serial);
      if (left != nullptr) {
        update.refusals.push_back(where + ": serial " + now->drive->serial + " is recorded at position " +
                                  std::to_string(left->position) + ", the drives have moved");
      }
    }
  }
  if (!update.refusals.empty()) {
    return update;
  }

  for (const auto& recorded : record.devices) {
    const Device* now = at_position(found, recorded.position);
    if (now == nullptr) {
      continue;
    }
    const std::string where = "position " + std::to_string(recorded.position);
    if (now->drive && recorded.drive && now->drive->serial != recorded.drive->serial) {
      update.changes.push_back(where + ": serial " + now->drive->serial + " replaces " + recorded.drive->serial);
    } else if (now->drive && !recorded.drive) {
      update.changes.push_back(where + ": a serial " + now->drive->serial + ", none was recorded");
    }
    if (!same_product(*now, recorded)) {
      update.changes.push_back(where + ": " + vendor_and_product(*now) + " replaces " + vendor_and_product(recorded));
    }
    for (const auto& change : field_changes(recorded, *now)) {
      update.changes.push_back(where + ": " + change.name + " " + change.found + " replaces " + change.recorded);
    }
  }
  update.record.devices = found;
  return update;
}
}  // namespace duatic::ecat_interface::internal::bus_record
