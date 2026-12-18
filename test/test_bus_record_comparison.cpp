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

#include <string>
#include <vector>

#include "duatic_ecat_interface/internal/tools/bus_record/comparison.hpp"

using namespace duatic::ecat_interface::internal::bus_record;  // NOLINT(build/namespaces)

namespace
{
Device drive_at(std::uint16_t position, const std::string& serial)
{
  return Device{ position, "DuaDrive", 0xabcd, 0x1234, 1, DriveIdentity{ "T", "M", serial } };
}

// Positions 1 to 3 are drives with serials A, B and C; position 4 is a junction without a serial.
BusRecord record()
{
  return BusRecord{ 1,
                    "ecat0",
                    "2026-12-18T10:02:11Z",
                    { drive_at(1, "A"), drive_at(2, "B"), drive_at(3, "C"),
                      Device{ 4, "Junction", 0xabcd, 0x5678, 1, std::nullopt } } };
}

std::vector<Device> found_with(const Device& replacement)
{
  auto devices = record().devices;
  devices[replacement.position - 1] = replacement;
  return devices;
}

using Lines = std::vector<std::string>;
}  // namespace

TEST(Comparison, FindsNothingWhenTheBusIsAsRecorded)
{
  const auto c = compare(record(), record().devices, {});
  EXPECT_TRUE(c.differences.empty());
  EXPECT_TRUE(c.warnings.empty());
}

TEST(Comparison, ReadsASwapAsASwap)
{
  auto swapped = record().devices;
  swapped[0].drive->serial = "B";
  swapped[1].drive->serial = "A";
  const Labels labels{ { 1, "arm/shoulder" }, { 2, "arm/elbow" } };
  EXPECT_EQ(compare(record(), swapped, labels).differences,
            (Lines{ "position 1 (arm/shoulder): serial B, recorded A. B is recorded at position 2 (arm/elbow)", "positi"
                                                                                                                "on 2 "
                                                                                                                "(arm/"
                                                                                                                "elbow)"
                                                                                                                ": "
                                                                                                                "serial"
                                                                                                                " A, "
                                                                                                                "record"
                                                                                                                "ed B. "
                                                                                                                "A is "
                                                                                                                "record"
                                                                                                                "ed at "
                                                                                                                "positi"
                                                                                                                "on 1 "
                                                                                                                "(arm/"
                                                                                                                "should"
                                                                                                                "er"
                                                                                                                ")" }));
}

TEST(Comparison, CountsOneDeviceThatAnswersInTheSingular)
{
  const std::vector<Device> first{ record().devices[0] };
  EXPECT_EQ(compare(record(), first, {}).differences, (Lines{ "1 device answers, 4 recorded" }));
}

TEST(Comparison, CountsTheDevicesThatAnswer)
{
  const std::vector<Device> first_two{ record().devices[0], record().devices[1] };
  EXPECT_EQ(compare(record(), first_two, {}).differences, (Lines{ "2 devices answer, 4 recorded" }));
}

TEST(Comparison, PassesAFlashedDriveAndSaysWhatChanged)
{
  auto flashed = drive_at(2, "B");
  flashed.name = "Other";
  flashed.revision = 2;
  const auto c = compare(record(), found_with(flashed), {});
  EXPECT_TRUE(c.differences.empty());
  EXPECT_EQ(c.warnings, (Lines{ "position 2: name Other, recorded DuaDrive", "position 2: revision 0x00000002, "
                                                                             "recorded 0x00000001" }));
}

TEST(Comparison, WarnsOfAnotherProductOfADriveWithTheSameSerial)
{
  auto other = drive_at(2, "B");
  other.product_code = 0x4321;
  const auto c = compare(record(), found_with(other), {});
  EXPECT_TRUE(c.differences.empty());
  EXPECT_EQ(c.warnings, (Lines{ "position 2: vendor 0x0000abcd product 0x00004321, recorded vendor 0x0000abcd "
                                "product 0x00001234" }));
}

TEST(Comparison, PutsTheLabelInAWarning)
{
  auto flashed = drive_at(2, "B");
  flashed.name = "Other";
  const auto c = compare(record(), found_with(flashed), { { 2, "arm/elbow" } });
  EXPECT_EQ(c.warnings, (Lines{ "position 2 (arm/elbow): name Other, recorded DuaDrive" }));
}

TEST(Comparison, NamesAnotherProductWhereNoSerialIs)
{
  Device other{ 4, "Junction", 0xabcd, 0x9999, 1, std::nullopt };
  const auto c = compare(record(), found_with(other), {});
  EXPECT_EQ(c.differences, (Lines{ "position 4: vendor 0x0000abcd product 0x00009999, recorded vendor 0x0000abcd "
                                   "product 0x00005678" }));
  EXPECT_TRUE(c.warnings.empty());
}

TEST(Comparison, SaysWhenASerialCannotBeRead)
{
  auto silent = drive_at(2, "B");
  silent.drive.reset();
  const auto c = compare(record(), found_with(silent), {});
  EXPECT_EQ(c.differences, (Lines{ "position 2: serial not readable, recorded B" }));
  EXPECT_TRUE(c.warnings.empty());
}

TEST(Comparison, HoldsALabelToARecordedDrive)
{
  EXPECT_EQ(compare(record(), record().devices, { { 5, "x" } }).differences, (Lines{ "position 5 (x): no such "
                                                                                     "device" }));
  EXPECT_EQ(compare(record(), record().devices, { { 4, "x" } }).differences, (Lines{ "position 4 (x): not recorded as "
                                                                                     "a drive" }));
}

TEST(Comparison, GivesNoWarningBesideALabelDifference)
{
  Device renamed{ 4, "Other", 0xabcd, 0x5678, 1, std::nullopt };
  const auto c = compare(record(), found_with(renamed), { { 4, "x" } });
  EXPECT_EQ(c.differences, (Lines{ "position 4 (x): not recorded as a drive" }));
  EXPECT_TRUE(c.warnings.empty());
}

TEST(Comparison, WarnsOfASerialWhereNoneWasRecorded)
{
  Device with_serial{ 4, "Junction", 0xabcd, 0x5678, 1, DriveIdentity{ "T", "M", "Q" } };
  const auto c = compare(record(), found_with(with_serial), {});
  EXPECT_TRUE(c.differences.empty());
  EXPECT_EQ(c.warnings, (Lines{ "position 4: serial Q, none recorded" }));
}

TEST(Comparison, GivesNoSerialWarningBesideAnotherProduct)
{
  Device other{ 4, "Junction", 0xabcd, 0x9999, 1, DriveIdentity{ "T", "M", "Q" } };
  const auto c = compare(record(), found_with(other), {});
  EXPECT_EQ(c.differences, (Lines{ "position 4: vendor 0x0000abcd product 0x00009999, recorded vendor 0x0000abcd "
                                   "product 0x00005678" }));
  EXPECT_TRUE(c.warnings.empty());
}

TEST(Comparison, WarnsOfAnotherTypeAndModel)
{
  auto flashed = drive_at(2, "B");
  flashed.drive->type = "T2";
  flashed.drive->model = "M2";
  const auto c = compare(record(), found_with(flashed), {});
  EXPECT_TRUE(c.differences.empty());
  EXPECT_EQ(c.warnings, (Lines{ "position 2: type T2, recorded T", "position 2: model M2, recorded M" }));
}

TEST(UpdateOf, TakesAnotherTypeAndModel)
{
  auto flashed = drive_at(2, "B");
  flashed.drive->type = "T2";
  flashed.drive->model = "M2";
  const auto u = update_of(record(), found_with(flashed));
  EXPECT_TRUE(u.refusals.empty());
  EXPECT_EQ(u.changes, (Lines{ "position 2: type T2 replaces T", "position 2: model M2 replaces M" }));
  EXPECT_EQ(u.record.devices[1].drive->type, "T2");
  EXPECT_EQ(u.record.devices[1].drive->model, "M2");
}

TEST(UpdateOf, KeepsTheRecordGivenWhenItRefuses)
{
  auto silent = drive_at(2, "Z");
  silent.drive.reset();
  silent.name = "Other";
  const auto u = update_of(record(), found_with(silent));
  ASSERT_FALSE(u.refusals.empty());
  EXPECT_EQ(u.record.devices.size(), record().devices.size());
  EXPECT_EQ(u.record.devices[1].name, "DuaDrive");
  ASSERT_TRUE(u.record.devices[1].drive.has_value());
  EXPECT_EQ(u.record.devices[1].drive->serial, "B");
  EXPECT_EQ(u.record.written, record().written);
}

TEST(UpdateOf, TakesWhatAFlashChanged)
{
  auto flashed = drive_at(2, "B");
  flashed.product_code = 0x4321;
  flashed.name = "Other";
  const auto u = update_of(record(), found_with(flashed));
  EXPECT_TRUE(u.refusals.empty());
  EXPECT_EQ(u.changes, (Lines{ "position 2: vendor 0x0000abcd product 0x00004321 replaces vendor 0x0000abcd product "
                               "0x00001234",
                               "position 2: name Other replaces DuaDrive" }));
  EXPECT_EQ(u.record.devices[1].product_code, 0x4321u);
}

TEST(UpdateOf, TakesAReplacedDrive)
{
  const auto u = update_of(record(), found_with(drive_at(2, "Z")));
  EXPECT_TRUE(u.refusals.empty());
  EXPECT_EQ(u.changes, (Lines{ "position 2: serial Z replaces B" }));
  EXPECT_EQ(u.record.devices[1].drive->serial, "Z");
}

TEST(UpdateOf, RefusesMovedDrives)
{
  auto swapped = record().devices;
  swapped[0].drive->serial = "B";
  swapped[1].drive->serial = "A";
  const auto u = update_of(record(), swapped);
  EXPECT_EQ(u.refusals, (Lines{ "position 1: serial B is recorded at position 2, the drives have moved", "position 2: "
                                                                                                         "serial A is "
                                                                                                         "recorded at "
                                                                                                         "position 1, "
                                                                                                         "the drives "
                                                                                                         "have "
                                                                                                         "moved" }));
  EXPECT_TRUE(u.changes.empty());
}

TEST(UpdateOf, RefusesWhenOneDeviceAnswers)
{
  const std::vector<Device> first{ record().devices[0] };
  EXPECT_EQ(update_of(record(), first).refusals, (Lines{ "1 device answers, 4 recorded" }));
}

TEST(UpdateOf, RefusesAMissingDevice)
{
  const std::vector<Device> three{ record().devices[0], record().devices[1], record().devices[2] };
  EXPECT_EQ(update_of(record(), three).refusals, (Lines{ "3 devices answer, 4 recorded" }));
}

TEST(UpdateOf, RefusesASerialThatCannotBeReadAnymore)
{
  auto silent = drive_at(2, "B");
  silent.drive.reset();
  EXPECT_EQ(update_of(record(), found_with(silent)).refusals, (Lines{ "position 2: serial not readable, recorded B" }));
}

TEST(UpdateOf, ChangesNothingWhenNothingChanged)
{
  const auto u = update_of(record(), record().devices);
  EXPECT_TRUE(u.refusals.empty());
  EXPECT_TRUE(u.changes.empty());
}

TEST(UpdateOf, RefusesADriveMovedIntoAPositionWithoutASerial)
{
  const BusRecord recorded{
    1, "ecat0", "2026-12-18T10:02:11Z", { drive_at(1, "A"), Device{ 2, "DuaDrive", 0xabcd, 0x1234, 1, std::nullopt } }
  };
  const std::vector<Device> now{ drive_at(1, "Z"), drive_at(2, "A") };
  const auto u = update_of(recorded, now);
  EXPECT_EQ(u.refusals, (Lines{ "position 2: serial A is recorded at position 1, the drives have moved" }));
  EXPECT_TRUE(u.changes.empty());
}

TEST(UpdateOf, TakesAnUnchangedBusWhoseDrivesShareASerial)
{
  const BusRecord recorded{ 1, "ecat0", "2026-12-18T10:02:11Z", { drive_at(1, "S"), drive_at(2, "S") } };
  const auto u = update_of(recorded, recorded.devices);
  EXPECT_TRUE(u.refusals.empty());
  EXPECT_TRUE(u.changes.empty());
}

TEST(UpdateOf, TakesANewSerialThatAnotherDriveStillHas)
{
  const BusRecord recorded{
    1, "ecat0", "2026-12-18T10:02:11Z", { drive_at(1, "A"), Device{ 2, "DuaDrive", 0xabcd, 0x1234, 1, std::nullopt } }
  };
  const std::vector<Device> now{ drive_at(1, "A"), drive_at(2, "A") };
  const auto u = update_of(recorded, now);
  EXPECT_TRUE(u.refusals.empty());
  EXPECT_EQ(u.changes, (Lines{ "position 2: a serial A, none was recorded" }));
}
