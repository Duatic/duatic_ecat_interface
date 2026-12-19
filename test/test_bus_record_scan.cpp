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

#include <gtest/gtest.h>

#include <sstream>
#include <string>
#include <string_view>

#include "duatic_ecat_interface/internal/tools/bus_record/bus_scan.hpp"

using namespace duatic::ecat_interface::internal::bus_record;  // NOLINT(build/namespaces)

namespace
{
const char* const kHeader = "sk               RefCnt Type Proto  Iface R Rmem   User   Inode\n";
}

TEST(EthercatSocketOpen, FindsAnEthercatSocketOnTheInterface)
{
  std::istringstream table(std::string(kHeader) + "000000005f2a3a4d 3      2    88a4   4     1 0      0      599105\n");
  EXPECT_TRUE(ethercat_socket_open(table, 4));
}

TEST(EthercatSocketOpen, FindsOneBoundToNoInterface)
{
  std::istringstream table(std::string(kHeader) + "000000005f2a3a4d 3      2    88a4   0     1 0      0      599105\n");
  EXPECT_TRUE(ethercat_socket_open(table, 4));
}

TEST(EthercatSocketOpen, IgnoresOtherProtocolsAndInterfaces)
{
  std::istringstream other_protocol(std::string(kHeader) + "00000000fefbef6c 3      2    0003   4     1 0      0      "
                                                           "1893  \n");
  EXPECT_FALSE(ethercat_socket_open(other_protocol, 4));
  std::istringstream other_interface(std::string(kHeader) + "000000005f2a3a4d 3      2    88a4   7     1 0      0      "
                                                            "599105\n");
  EXPECT_FALSE(ethercat_socket_open(other_interface, 4));
}

TEST(EthercatSocketOpen, ReadsAnEmptyTable)
{
  std::istringstream table{ std::string(kHeader) };
  EXPECT_FALSE(ethercat_socket_open(table, 4));
}

TEST(EthercatSocketOpen, RefusesATableWithoutAHeader)
{
  std::istringstream table{ std::string() };
  EXPECT_THROW(ethercat_socket_open(table, 4), BusScanError);
}

TEST(EthercatSocketOpen, ReadsPastARowThatDoesNotParse)
{
  std::istringstream table(std::string(kHeader) + "not a socket\n" +
                           "000000005f2a3a4d 3      2    88a4   4     1 0      0      599105\n");
  EXPECT_TRUE(ethercat_socket_open(table, 4));
}

TEST(PrintableOrEmpty, KeepsASerial)
{
  EXPECT_EQ(printable_or_empty("DD-0042"), "DD-0042");
}

TEST(PrintableOrEmpty, CutsPaddingAfterIt)
{
  EXPECT_EQ(printable_or_empty(std::string_view("DD-0042  \0\0", 11)), "DD-0042");
}

TEST(PrintableOrEmpty, GivesNothingForBytesThatDoNotPrint)
{
  EXPECT_EQ(printable_or_empty("\x01\xff"), "");
}
