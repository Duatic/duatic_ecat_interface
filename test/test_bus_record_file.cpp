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

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "duatic_ecat_interface/internal/tools/bus_record/bus_record.hpp"

using namespace duatic::ecat_interface::internal::bus_record;  // NOLINT(build/namespaces)

namespace
{
const BusRecord example_record{ 1,
                                "ecat0",
                                "2026-12-18T10:02:11Z",
                                { Device{ 1, "DuaDrive", 0xabcd, 0x1234, 1, DriveIdentity{ "T", "M", "S-1" } },
                                  Device{ 2, "Junction", 0xabcd, 0x5678, 1, std::nullopt } } };

std::string text_of(const std::filesystem::path& file)
{
  std::ifstream in(file);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

void write_text(const std::filesystem::path& file, const std::string& text)
{
  std::ofstream(file) << text;
}

std::filesystem::path fresh_directory(const std::string& name)
{
  const auto directory = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove_all(directory);
  std::filesystem::create_directories(directory);
  return directory;
}

bool ends_with(const std::string& text, const std::string& suffix)
{
  return text.size() >= suffix.size() && text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}
}  // namespace

TEST(BusRecordFile, ComesBackAsWritten)
{
  const auto file = std::filesystem::temp_directory_path() / "bus_record_round_trip.yaml";
  write_record(file, example_record);
  const auto read = read_record(file);
  EXPECT_EQ(read.format, 1);
  EXPECT_EQ(read.bus, "ecat0");
  EXPECT_EQ(read.written, "2026-12-18T10:02:11Z");
  ASSERT_EQ(read.devices.size(), 2u);
  EXPECT_EQ(read.devices[0].position, 1u);
  EXPECT_EQ(read.devices[0].name, "DuaDrive");
  EXPECT_EQ(read.devices[0].vendor_id, 0xabcdu);
  EXPECT_EQ(read.devices[0].product_code, 0x1234u);
  EXPECT_EQ(read.devices[0].revision, 1u);
  ASSERT_TRUE(read.devices[0].drive.has_value());
  EXPECT_EQ(read.devices[0].drive->type, "T");
  EXPECT_EQ(read.devices[0].drive->model, "M");
  EXPECT_EQ(read.devices[0].drive->serial, "S-1");
  EXPECT_EQ(read.devices[1].position, 2u);
  EXPECT_EQ(read.devices[1].product_code, 0x5678u);
  EXPECT_FALSE(read.devices[1].drive.has_value());
}

TEST(BusRecordFile, WritesIdsAsHex)
{
  const auto file = std::filesystem::temp_directory_path() / "bus_record_hex.yaml";
  write_record(file, example_record);
  const auto text = text_of(file);
  EXPECT_NE(text.find("vendor_id: 0x0000abcd"), std::string::npos) << text;
  EXPECT_NE(text.find("product_code: 0x00001234"), std::string::npos) << text;
  EXPECT_NE(text.find("revision: 0x00000001"), std::string::npos) << text;
}

TEST(BusRecordFile, RefusesANewerFormat)
{
  const auto file = fresh_directory("bus_record_newer") / "newer.yaml";
  write_text(file, "format: 2\nbus: ecat0\nwritten: x\ndevices: []\n");
  try {
    read_record(file);
    FAIL() << "read_record accepted a newer format";
  } catch (const RecordError& error) {
    const std::string message = error.what();
    EXPECT_EQ(message.find(file.string() + ":"), 0u) << message;
    EXPECT_TRUE(ends_with(message, "format 2 is newer than this tool reads (1)")) << message;
  }
}

TEST(BusRecordFile, RefusesPositionsThatAreNotOneToNInOrder)
{
  const auto file = fresh_directory("bus_record_positions") / "positions.yaml";
  BusRecord record = example_record;
  record.devices = { Device{ 1, "A", 1, 1, 1, std::nullopt }, Device{ 2, "B", 1, 1, 1, std::nullopt },
                     Device{ 3, "C", 1, 1, 1, std::nullopt }, Device{ 5, "D", 1, 1, 1, std::nullopt } };
  write_record(file, record);
  try {
    read_record(file);
    FAIL() << "read_record accepted positions that are not 1 to N in order";
  } catch (const RecordError& error) {
    const std::string message = error.what();
    EXPECT_EQ(message.find(file.string() + ":"), 0u) << message;
    EXPECT_TRUE(ends_with(message, "position 5 where 4 was expected")) << message;
  }
}

TEST(BusRecordFile, RefusesAFileWithoutDevices)
{
  const auto file = fresh_directory("bus_record_no_devices") / "no_devices.yaml";
  write_text(file, "format: 1\nbus: ecat0\n");
  try {
    read_record(file);
    FAIL() << "read_record accepted a file without devices";
  } catch (const RecordError& error) {
    EXPECT_EQ(std::string(error.what()).find(file.string() + ":"), 0u) << error.what();
  }
}

TEST(BusRecordFile, RefusesARecordWithoutAnyDevice)
{
  const auto file = fresh_directory("bus_record_empty_devices") / "empty.yaml";
  write_text(file, "format: 1\nbus: ecat0\nwritten: x\ndevices: []\n");
  try {
    read_record(file);
    FAIL() << "read_record accepted a record without any device";
  } catch (const RecordError& error) {
    EXPECT_EQ(std::string(error.what()), file.string() + ": lists no device");
  }
}

TEST(BusRecordFile, RefusesAFormatBelowOne)
{
  const auto file = fresh_directory("bus_record_format_zero") / "zero.yaml";
  write_text(file, "format: 0\nbus: ecat0\nwritten: x\ndevices: []\n");
  try {
    read_record(file);
    FAIL() << "read_record accepted format 0";
  } catch (const RecordError& error) {
    EXPECT_EQ(std::string(error.what()), file.string() + ": format 0 is not a format of this tool");
  }
}

TEST(BusRecordFile, RefusesADriveWithoutASerial)
{
  const auto file = fresh_directory("bus_record_empty_serial") / "empty_serial.yaml";
  BusRecord record = example_record;
  record.devices[0].drive->serial = "";
  write_record(file, record);
  try {
    read_record(file);
    FAIL() << "read_record accepted a drive without a serial";
  } catch (const RecordError& error) {
    EXPECT_EQ(std::string(error.what()), file.string() + ": position 1 has a drive without a serial");
  }
}

TEST(BusRecordFile, NamesTheLineOfASyntaxError)
{
  const auto file = fresh_directory("bus_record_syntax") / "syntax.yaml";
  write_text(file, "format: 1\nbus: ecat0\nwritten: a: b\n");
  try {
    read_record(file);
    FAIL() << "read_record accepted a syntax error";
  } catch (const RecordError& error) {
    const std::string message = error.what();
    EXPECT_EQ(message.find(file.string() + ":"), 0u) << message;
    EXPECT_NE(message.find("line 3"), std::string::npos) << message;
  }
}

TEST(BusRecordFile, RefusesADirectoryAsARecord)
{
  const auto directory = fresh_directory("bus_record_directory");
  EXPECT_THROW(read_record(directory), RecordError);
}

TEST(BusRecordFile, SaysWhyItCannotWrite)
{
  const auto file = std::filesystem::temp_directory_path() / "bus_record_missing_directory" / "ecat0.yaml";
  std::filesystem::remove_all(file.parent_path());
  try {
    write_record(file, example_record);
    FAIL() << "write_record wrote into a directory that does not exist";
  } catch (const RecordError& error) {
    const std::string message = error.what();
    EXPECT_EQ(message.find(file.string() + ":"), 0u) << message;
    EXPECT_NE(message.find("cannot be written: "), std::string::npos) << message;
  }
}

TEST(BusRecordFile, LeavesNoPartOfAFileWhenItCannotWrite)
{
  const auto directory = std::filesystem::temp_directory_path() / "bus_record_missing_directory";
  std::filesystem::remove_all(directory);
  EXPECT_THROW(write_record(directory / "ecat0.yaml", example_record), RecordError);
  EXPECT_FALSE(std::filesystem::exists(directory));
}

TEST(BusRecordFile, KeepsTheRecordItReplaces)
{
  const auto file = fresh_directory("bus_record_previous") / "ecat0.yaml";
  BusRecord second = example_record;
  second.written = "2026-12-19T08:00:00Z";
  write_record(file, example_record);
  write_record(file, second);
  auto previous = file;
  previous += ".previous";
  EXPECT_EQ(read_record(previous).written, "2026-12-18T10:02:11Z");
  EXPECT_EQ(read_record(file).written, "2026-12-19T08:00:00Z");
}

TEST(BusRecordFile, LeavesTheRecordInPlaceWhenThePreviousCannotBeKept)
{
  const auto file = fresh_directory("bus_record_previous_blocked") / "ecat0.yaml";
  auto previous = file;
  previous += ".previous";
  auto temporary = file;
  temporary += ".tmp";
  write_record(file, example_record);
  std::filesystem::create_directory(previous);
  write_text(previous / "kept", "x");
  BusRecord second = example_record;
  second.written = "2026-12-19T08:00:00Z";
  EXPECT_THROW(write_record(file, second), RecordError);
  EXPECT_EQ(read_record(file).written, "2026-12-18T10:02:11Z");
  EXPECT_FALSE(std::filesystem::exists(temporary));
}

TEST(DefaultRecordFile, IsNamedAfterTheInterface)
{
  EXPECT_EQ(default_record_file("ecat0"), "/srv/duatic/ecat/ecat0.yaml");
}
