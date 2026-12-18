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

#include "duatic_ecat_interface/internal/soem/esc_registers.hpp"

#include <sstream>

namespace duatic::ecat_interface::internal::soem
{

bool read_register(ecx_portt* port, const uint16 configadr, const uint16 address, const uint16 size, void* data)
{
  for (int attempt = 0; attempt < EC_DEFAULTRETRIES; attempt++) {
    if (ecx_FPRD(port, configadr, address, size, data, EC_TIMEOUTRET) > 0) {
      return true;
    }
  }
  return false;
}

bool sync_manager_active(const ec_smt& sync_manager)
{
  return ((etohl(sync_manager.SMflags) >> 16) & 0x01) != 0;
}

std::optional<std::string> sync_manager_mismatch(const std::size_t index, const ec_smt& actual, const ec_smt& expected)
{
  if (actual.StartAddr == expected.StartAddr && actual.SMlength == expected.SMlength &&
      sync_manager_active(actual) == sync_manager_active(expected)) {
    return std::nullopt;
  }
  std::ostringstream text;
  text << "SM" << index << " is 0x" << std::hex << etohs(actual.StartAddr) << "/" << std::dec << etohs(actual.SMlength)
       << (sync_manager_active(actual) ? " (active)" : " (inactive)") << " after configuring 0x" << std::hex
       << etohs(expected.StartAddr) << "/" << std::dec << etohs(expected.SMlength)
       << (sync_manager_active(expected) ? " (active)" : " (inactive)");
  return text.str();
}

std::optional<std::string> fmmu_mismatch(const std::size_t index, const ec_fmmut& actual, const ec_fmmut& expected)
{
  if (actual.LogStart == expected.LogStart && actual.LogLength == expected.LogLength &&
      actual.PhysStart == expected.PhysStart && actual.FMMUactive == expected.FMMUactive) {
    return std::nullopt;
  }
  std::ostringstream text;
  text << "FMMU" << index << " is logical 0x" << std::hex << etohl(actual.LogStart) << "/" << std::dec
       << etohs(actual.LogLength) << " physical 0x" << std::hex << etohs(actual.PhysStart) << std::dec << " active "
       << static_cast<int>(actual.FMMUactive) << " after configuring logical 0x" << std::hex << etohl(expected.LogStart)
       << "/" << std::dec << etohs(expected.LogLength) << " physical 0x" << std::hex << etohs(expected.PhysStart)
       << std::dec << " active " << static_cast<int>(expected.FMMUactive);
  return text.str();
}

std::optional<std::string> sync0_mismatch(const uint8_t activation, const uint32_t cycle, const uint32_t expected_cycle)
{
  std::ostringstream text;
  if (activation != sync0_activation) {
    text << "SYNC0 activation (0x0981) reads 0x" << std::hex << static_cast<int>(activation) << " but 0x"
         << static_cast<int>(sync0_activation) << " was written";
    return text.str();
  }
  if (etohl(cycle) != expected_cycle) {
    text << "SYNC0 cycle time (0x09A0) reads 0x" << std::hex << etohl(cycle) << " but 0x" << expected_cycle
         << " was written";
    return text.str();
  }
  return std::nullopt;
}

}  // namespace duatic::ecat_interface::internal::soem
