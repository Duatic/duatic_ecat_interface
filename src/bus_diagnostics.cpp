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
#include "duatic_ecat_interface/bus_diagnostics.hpp"

#include <algorithm>
#include <array>
#include <string_view>
#include <utility>
#include <sstream>
#include <iomanip>

namespace duatic::ecat_interface
{
namespace
{
void print_timing(std::ostream& os, const char* label, const ExecutorTimingDiagnostics& t)
{
  const auto flags = os.flags();
  const auto prec = os.precision();

  os << "  " << label << ":\n";
  os << "    last update:       " << t.last_update_tp.time_since_epoch().count() << " ns (monotonic)\n";
  os << "    last period:       " << t.last_update_period.count() << " us\n";
  os << "    last duration:     " << t.last_update_duration.count() << " us\n";
  os << std::fixed << std::setprecision(6);
  os << "    avg update rate:   " << t.average_update_rate << " Hz\n";
  os << "    avg duration:      " << t.average_update_duration << " us\n";
  os.flags(flags);
  os.precision(prec);
  os << "    running:           " << (t.is_running ? "yes" : "no") << "\n";

  // RT-thread-only fields
  if (t.missed_rate_steps) {
    os << "    missed rate steps: " << *t.missed_rate_steps << "\n";
  }
  if (t.accumulated_delay) {
    os << "    accumulated delay: " << t.accumulated_delay->count() << " ns\n";
  }
}

// AL Status Codes (ETG.1000.6 Table 11, ETG.1020)
constexpr std::array<std::pair<ALStatusCode, std::string_view>, 52> al_status_codes{ {
    { 0x0000, "No error" },
    { 0x0001, "Unspecified error" },
    { 0x0002, "No memory" },
    { 0x0011, "Invalid requested state change" },
    { 0x0012, "Unknown requested state" },
    { 0x0013, "Bootstrap not supported" },
    { 0x0014, "No valid firmware" },
    { 0x0015, "Invalid mailbox configuration" },
    { 0x0016, "Invalid mailbox configuration" },
    { 0x0017, "Invalid sync manager configuration" },
    { 0x0018, "No valid inputs available" },
    { 0x0019, "No valid outputs" },
    { 0x001A, "Synchronization error" },
    { 0x001B, "Sync manager watchdog" },
    { 0x001C, "Invalid sync Manager types" },
    { 0x001D, "Invalid output configuration" },
    { 0x001E, "Invalid input configuration" },
    { 0x001F, "Invalid watchdog configuration" },
    { 0x0020, "Slave needs cold start" },
    { 0x0021, "Slave needs INIT" },
    { 0x0022, "Slave needs PREOP" },
    { 0x0023, "Slave needs SAFEOP" },
    { 0x0024, "Invalid input mapping" },
    { 0x0025, "Invalid output mapping" },
    { 0x0026, "Inconsistent settings" },
    { 0x0027, "Freerun not supported" },
    { 0x0028, "Synchronisation not supported" },
    { 0x0029, "Freerun needs 3buffer mode" },
    { 0x002A, "Background watchdog" },
    { 0x002B, "No valid Inputs and Outputs" },
    { 0x002C, "Fatal sync error" },
    { 0x002D, "No sync error" },
    { 0x002E, "Invalid input FMMU configuration" },
    { 0x0030, "Invalid DC SYNC configuration" },
    { 0x0031, "Invalid DC latch configuration" },
    { 0x0032, "PLL error" },
    { 0x0033, "DC sync IO error" },
    { 0x0034, "DC sync timeout error" },
    { 0x0035, "DC invalid sync cycle time" },
    { 0x0036, "DC invalid sync0 cycle time" },
    { 0x0037, "DC invalid sync1 cycle time" },
    { 0x0041, "MBX_AOE" },
    { 0x0042, "MBX_EOE" },
    { 0x0043, "MBX_COE" },
    { 0x0044, "MBX_FOE" },
    { 0x0045, "MBX_SOE" },
    { 0x004F, "MBX_VOE" },
    { 0x0050, "EEPROM no access" },
    { 0x0051, "EEPROM error" },
    { 0x0060, "Slave restarted locally" },
    { 0x0061, "Device identification value updated" },
    { 0x00F0, "Application controller available" },
} };
}  // namespace

std::string al_status_code_to_string(const ALStatusCode code)
{
  const auto entry =
      std::find_if(al_status_codes.begin(), al_status_codes.end(), [code](const auto& e) { return e.first == code; });
  return std::string(entry != al_status_codes.end() ? entry->second : "Unknown");
}

std::string to_string(const DiagnosticsSnapshot& snap)
{
  std::ostringstream os;

  os << "=== EtherCAT Diagnostics ===\n";
  os << "snapshot timestamp: " << snap.timestamp.time_since_epoch().count() << " ns (monotonic)\n";

  // Bus-wide
  os << "\n-- Bus --\n";
  os << "  master link:    " << (snap.bus.link_up ? "up" : "down") << "\n";
  os << "  frames sent:    " << snap.bus.frames_sent << "\n";
  os << "  frames lost:    " << snap.bus.frames_lost << "\n";
  os << "  wkc mismatches: " << snap.bus.wkc_mismatches << "\n";
  os << "  invalid cycles: " << snap.bus.invalid_cycles << " (" << snap.bus.consecutive_invalid_cycles
     << " in a row)\n";
  os << "  process data:   " << (snap.bus.process_data_fault ? "FAULT" : "ok") << "\n";

  // Mailbox (cumulative, for the lifetime of the bus)
  os << "\n-- Mailbox --\n";
  os << "  aborts:      " << snap.mailbox.aborts << "\n";
  os << "  timeouts:    " << snap.mailbox.timeouts << "\n";
  os << "  emergencies: " << snap.mailbox.emergencies << "\n";
  os << "  dropped:     " << snap.mailbox.events_dropped << "\n";

  // Per-slave
  os << "\n-- Slaves (" << snap.slaves.size() << ") --\n";
  for (const auto& s : snap.slaves) {
    os << "  [" << std::setw(2) << s.position << "] " << std::setw(11) << std::left << to_string(s.state) << std::right
       << " | " << (s.online ? "online " : "OFFLINE") << " | " << (s.error_indication ? "ERROR" : "ok   ") << " | AL 0x"
       << std::setfill('0') << std::setw(4) << std::hex << s.al_status_code << std::dec << std::setfill(' ') << " ("
       << al_status_code_to_string(s.al_status_code) << ")\n";

    os << "        ports (updated " << s.ports_update_timestamp.time_since_epoch().count() << " ns):\n";
    for (std::size_t p = 0; p < s.ports.size(); ++p) {
      const auto& port = s.ports[p];
      // Skip fully-quiet ports (down, no errors) to keep the output focused on wired ports.
      if (!port.link_up && port.invalid_frames == 0 && port.rx_errors == 0 && port.lost_links == 0) {
        continue;
      }
      os << "          port " << p << ": " << (port.link_up ? "up  " : "down") << "  invalid=" << port.invalid_frames
         << "  rx_err=" << port.rx_errors << "  lost_links=" << port.lost_links << "\n";
    }

    std::string active_ports_list;
    for (std::size_t p = 0; p < s.topology.active_ports.size(); ++p) {
      if (s.topology.active_ports[p]) {
        active_ports_list += (active_ports_list.empty() ? "" : ",") + std::to_string(p);
      }
    }
    os << "        topology: parent=" << s.topology.parent << " (port " << static_cast<int>(s.topology.parent_port)
       << " -> entry port " << static_cast<int>(s.topology.entry_port) << ")"
       << "  active_ports=[" << active_ports_list << "]"
       << "  propagation_delay=" << s.topology.propagation_delay_ns << " ns\n";

    os << "        dc chain: next=" << s.topology.dc_next << "  previous=" << s.topology.dc_previous << "\n";
    const bool any_dc_receive_time =
        std::any_of(s.topology.dc_port_receive_time_ns.begin(), s.topology.dc_port_receive_time_ns.end(),
                    [](int32_t t) { return t != 0; });
    if (any_dc_receive_time) {
      os << "        dc port receive times [ns]:";
      for (std::size_t p = 0; p < s.topology.dc_port_receive_time_ns.size(); ++p) {
        os << "  port " << p << "=" << s.topology.dc_port_receive_time_ns[p];
      }
      os << "\n";
    }
  }

  // Executor (optional)
  if (snap.executor) {
    const auto& e = *snap.executor;
    os << "\n-- Executor --\n";
    os << "  spinning: " << (e.is_spinning ? "yes" : "no") << "\n";
    print_timing(os, "rt thread", e.rt_thread_stats);
    print_timing(os, "service thread", e.service_thread_stats);
  }

  return os.str();
}

std::ostream& operator<<(std::ostream& os, const DiagnosticsSnapshot& snap)
{
  return os << to_string(snap);
}
}  // namespace duatic::ecat_interface
