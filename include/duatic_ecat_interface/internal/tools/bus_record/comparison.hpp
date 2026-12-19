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
#include <map>
#include <string>
#include <vector>

#include "duatic_ecat_interface/internal/tools/bus_record/bus_record.hpp"

namespace duatic::ecat_interface::internal::bus_record
{
/** @brief Text per position of one bus. */
using Labels = std::map<std::uint16_t, std::string>;

/** @brief What a comparison of a record with a bus found. */
struct Comparison
{
  /** @brief What makes the bus another one than recorded. */
  std::vector<std::string> differences;
  /** @brief Stored values that no longer match and decide nothing. */
  std::vector<std::string> warnings;
};

/** @brief What an update of a record would do. */
struct Update
{
  /** @brief Why the record cannot be updated; empty when it can. */
  std::vector<std::string> refusals;
  /** @brief One line per field the update changes. */
  std::vector<std::string> changes;
  /** @brief The new record when nothing is refused, otherwise the record given. */
  BusRecord record;
};

/**
 * @brief Compares a record with the devices found on a bus.
 * @pre The devices of the record and the found devices are at positions 1 to N in order.
 * @param record The recorded bus.
 * @param found The devices found now.
 * @param labels Text per position, used in the lines.
 * @return The differences and warnings.
 */
auto compare(const BusRecord& record, const std::vector<Device>& found, const Labels& labels) -> Comparison;

/**
 * @brief Works out what an update of a record to the devices found would change.
 * @pre The devices of the record and the found devices are at positions 1 to N in order.
 * @param record The recorded bus.
 * @param found The devices found now.
 * @return The refusals, the changes and the new record.
 */
auto update_of(const BusRecord& record, const std::vector<Device>& found) -> Update;
}  // namespace duatic::ecat_interface::internal::bus_record
