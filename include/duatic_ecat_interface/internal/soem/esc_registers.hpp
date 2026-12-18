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

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "duatic_ecat_interface/internal/soem/soem_context.hpp"

namespace duatic::ecat_interface::internal::soem
{

/// SYNC0 activation register (0x0981) value ecx_dcsync0() writes: activation and SYNC0 generation enabled
constexpr uint8_t sync0_activation = 0x03;

/**
 * @brief Reads a register of a device by its configured address. A lost frame is repeated EC_DEFAULTRETRIES times, so
 * the read is meant for registers whose read has no side effect.
 * @return true if a device answered
 */
bool read_register(ecx_portt* port, uint16 configadr, uint16 address, uint16 size, void* data);

/// True if the activate register of a SyncManager (bit 0 of the third flag byte) enables it
bool sync_manager_active(const ec_smt& sync_manager);

/**
 * The functions below compare a register as read back from a device with what was written. They return nullopt if both
 * agree, otherwise a description of the difference for the log (without the device, the caller names it).
 * The registers are compared as they are on the wire, so both sides must be in the same byte order.
 */

/// SyncManager `index`: start address, length and activation
std::optional<std::string> sync_manager_mismatch(std::size_t index, const ec_smt& actual, const ec_smt& expected);

/// FMMU `index`: logical start and length, physical start and activation
std::optional<std::string> fmmu_mismatch(std::size_t index, const ec_fmmut& actual, const ec_fmmut& expected);

/// SYNC0 activation (0x0981) and cycle time (0x09A0, as read from the device) against the cycle time written
std::optional<std::string> sync0_mismatch(uint8_t activation, uint32_t cycle, uint32_t expected_cycle);

}  // namespace duatic::ecat_interface::internal::soem
