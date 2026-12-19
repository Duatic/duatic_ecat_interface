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

#include "duatic_ecat_interface/internal/tools/bus_record/bus_scan.hpp"

#include <net/if.h>

#include <algorithm>
#include <fstream>
#include <sstream>

namespace duatic::ecat_interface::internal::bus_record
{
namespace
{
constexpr unsigned kEthercatProtocol = 0x88a4;
}

auto ethercat_socket_open(std::istream& packet_sockets, unsigned interface_index) -> bool
{
  std::string line;
  if (!std::getline(packet_sockets, line)) {
    throw BusScanError("/proc/net/packet cannot be read");
  }
  while (std::getline(packet_sockets, line)) {
    std::istringstream fields(line);
    std::string socket;
    std::string references;
    std::string type;
    unsigned protocol = 0;
    unsigned interface = 0;
    if (!(fields >> socket >> references >> type >> std::hex >> protocol >> std::dec >> interface)) {
      continue;
    }
    if (protocol == kEthercatProtocol && (interface == interface_index || interface == 0)) {
      return true;
    }
  }
  if (packet_sockets.bad()) {
    throw BusScanError("/proc/net/packet cannot be read");
  }
  return false;
}

auto bus_in_use(const std::string& bus) -> bool
{
  const unsigned interface_index = if_nametoindex(bus.c_str());
  if (interface_index == 0) {
    return false;
  }
  std::ifstream packet_sockets("/proc/net/packet");
  if (!packet_sockets) {
    throw BusScanError("/proc/net/packet cannot be read");
  }
  return ethercat_socket_open(packet_sockets, interface_index);
}

auto printable_or_empty(std::string_view bytes) -> std::string
{
  const auto last = bytes.find_last_not_of(std::string_view(" \0", 2));
  if (last == std::string_view::npos) {
    return {};
  }
  const std::string_view kept = bytes.substr(0, last + 1);
  const bool all_print = std::all_of(kept.begin(), kept.end(), [](char byte) {
    const auto code = static_cast<unsigned char>(byte);
    return code >= 0x20 && code <= 0x7e;
  });
  return all_print ? std::string(kept) : std::string();
}
}  // namespace duatic::ecat_interface::internal::bus_record
