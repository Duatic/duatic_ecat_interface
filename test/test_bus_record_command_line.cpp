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
#include <unistd.h>

#include <atomic>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "duatic_ecat_interface/internal/tools/bus_record/command_line.hpp"

using namespace duatic::ecat_interface::internal::bus_record;  // NOLINT(build/namespaces)

namespace
{
const char* const now_text = "2026-01-02T03:04:05Z";
const char* const recorded_text = "2026-12-18T10:02:11Z";

Device drive_at(std::uint16_t position, const std::string& serial, std::uint32_t revision = 1)
{
  return Device{ position, "DuaDrive", 0xabcd, 0x1234, revision, DriveIdentity{ "T", "M", serial } };
}

Device junction_at(std::uint16_t position)
{
  return Device{ position, "Junction", 0xabcd, 0x5678, 1, std::nullopt };
}

BusRecord record_of(const std::string& bus)
{
  return BusRecord{ 1, bus, recorded_text, { drive_at(1, "A"), drive_at(2, "B") } };
}

struct Result
{
  int code{};
  std::string out;
  std::string err;
};

std::string text_of(const std::filesystem::path& file)
{
  std::ifstream in(file);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

class BusRecordRun : public ::testing::Test
{
protected:
  void SetUp() override
  {
    static std::atomic<int> counter{ 0 };
    directory_ = std::filesystem::temp_directory_path() /
                 ("bus_record_command_line_" + std::to_string(counter++) + "_" + std::to_string(getpid()));
    std::filesystem::remove_all(directory_);
    std::filesystem::create_directories(directory_);
    file_ = directory_ / "record.yaml";
  }

  void TearDown() override
  {
    std::filesystem::remove_all(directory_);
  }

  Command command(Verb verb, const std::string& bus = "ecat0") const
  {
    Command result;
    result.verb = verb;
    result.buses = { bus };
    result.record = file_;
    return result;
  }

  Environment environment_for(std::vector<Device> found, bool in_use = false) const
  {
    return Environment{ [found](const std::string&) { return found; }, [in_use](const std::string&) { return in_use; },
                        [] { return std::string(now_text); } };
  }

  Environment environment_failing_any_scan() const
  {
    Environment environment = environment_for({});
    environment.scan = [](const std::string&) -> std::vector<Device> {
      ADD_FAILURE() << "scanned a bus the command refuses";
      return {};
    };
    return environment;
  }

  Environment environment_not_ready() const
  {
    Environment environment = environment_for({});
    environment.scan = [](const std::string&) -> std::vector<Device> {
      throw BusNotReadyError("Devices did not reach 'PRE_OP' state");
    };
    return environment;
  }

  static Result run_with(const Command& command, const Environment& environment)
  {
    std::ostringstream out;
    std::ostringstream err;
    const int code = run(command, environment, out, err);
    return Result{ code, out.str(), err.str() };
  }

  std::filesystem::path directory_;
  std::filesystem::path file_;
};

std::vector<std::string> arguments_of(const std::string& line)
{
  std::vector<std::string> arguments;
  std::istringstream words(line);
  std::string word;
  while (words >> word) {
    arguments.push_back(word);
  }
  return arguments;
}

void expect_usage_error(const std::string& line)
{
  EXPECT_THROW(parse_command_line(arguments_of(line)), UsageError) << line;
}
}  // namespace

TEST(BusRecordCommandLine, ReadsALabelAndItsBus)
{
  const auto command = parse_command_line({ "validate", "--label", "ecat0:10=arm/elbow" });
  EXPECT_EQ(command.verb, Verb::Validate);
  EXPECT_EQ(command.buses, std::vector<std::string>{ "ecat0" });
  EXPECT_EQ(command.labels.at("ecat0").at(10), "arm/elbow");
}

TEST(BusRecordCommandLine, KeepsColonsAndEqualsSignsInALabelText)
{
  const auto command = parse_command_line({ "validate", "--label", "ecat0:3=a:b=c/d" });
  EXPECT_EQ(command.labels.at("ecat0").at(3), "a:b=c/d");
}

TEST(BusRecordCommandLine, ListsEachBusOnceBusesFirst)
{
  const auto command = parse_command_line(
      { "validate", "--label", "ecat1:2=x", "--bus", "ecat0", "--bus", "ecat1", "--label", "ecat1:3=y" });
  EXPECT_EQ(command.buses, (std::vector<std::string>{ "ecat0", "ecat1" }));
  EXPECT_EQ(command.labels.at("ecat1").size(), 2U);
}

TEST(BusRecordCommandLine, ReadsTheOptionsOfEachVerb)
{
  const auto write = parse_command_line({ "write", "--bus", "ecat0", "--record", "/tmp/a.yaml", "--force" });
  EXPECT_EQ(write.verb, Verb::Write);
  EXPECT_TRUE(write.force);
  EXPECT_EQ(write.record, std::filesystem::path("/tmp/a.yaml"));
  EXPECT_FALSE(write.pass_when_in_use);

  const auto update = parse_command_line({ "update", "--bus", "ecat0" });
  EXPECT_EQ(update.verb, Verb::Update);
  EXPECT_FALSE(update.record.has_value());
  EXPECT_FALSE(update.force);

  const auto validate = parse_command_line({ "validate", "--bus", "ecat0", "--pass-when-in-use" });
  EXPECT_TRUE(validate.pass_when_in_use);
}

TEST(BusRecordCommandLine, RefusesABusNameThatIsNoInterface)
{
  EXPECT_THROW(parse_command_line({ "validate", "--bus", "../x" }), UsageError);
  EXPECT_THROW(parse_command_line({ "validate", "--bus", "" }), UsageError);
  EXPECT_THROW(parse_command_line({ "validate", "--bus", "abcdefghijklmnop" }), UsageError);
  EXPECT_THROW(parse_command_line({ "validate", "--label", "../x:1=a" }), UsageError);
  EXPECT_NO_THROW(parse_command_line({ "validate", "--bus", "abcdefghijklmno" }));
}

TEST(BusRecordCommandLine, NamesTheArgumentOfABadBus)
{
  try {
    parse_command_line({ "validate", "--bus", "../x" });
    FAIL();
  } catch (const UsageError& error) {
    EXPECT_NE(std::string(error.what()).find("../x"), std::string::npos);
  }
}

TEST(BusRecordCommandLine, RefusesABadLabel)
{
  for (const std::string label : { "ecat0", "ecat0:10", "ecat0:10=", "ecat0:=x", "ecat0:0=x", "ecat0:65536=x",
                                   "ecat0:-1=x", "ecat0:1a=x", "ecat0:+1=x", "10=x", ":10=x" }) {
    try {
      parse_command_line({ "validate", "--label", label });
      FAIL() << label;
    } catch (const UsageError& error) {
      EXPECT_NE(std::string(error.what()).find(label), std::string::npos) << label;
    }
  }
  const auto command = parse_command_line({ "validate", "--label", "ecat0:65535=x" });
  EXPECT_EQ(command.labels.at("ecat0").at(65535), "x");
}

TEST(BusRecordCommandLine, RefusesOneRecordForTwoBuses)
{
  expect_usage_error("validate --bus ecat0 --bus ecat1 --record /tmp/a.yaml");
  expect_usage_error("validate --bus ecat0 --label ecat1:1=x --record /tmp/a.yaml");
}

TEST(BusRecordCommandLine, RefusesValidateWithoutABus)
{
  expect_usage_error("validate");
  expect_usage_error("validate --pass-when-in-use");
}

TEST(BusRecordCommandLine, RefusesWriteAndUpdateWithoutExactlyOneBus)
{
  expect_usage_error("write");
  expect_usage_error("update");
  expect_usage_error("write --bus ecat0 --bus ecat1");
  expect_usage_error("update --bus ecat0 --bus ecat1");
}

TEST(BusRecordCommandLine, RefusesForceOnValidateAndPassWhenInUseOnWrite)
{
  expect_usage_error("validate --bus ecat0 --force");
  expect_usage_error("write --bus ecat0 --pass-when-in-use");
}

TEST(BusRecordCommandLine, RefusesLabelsAndForceOnUpdate)
{
  expect_usage_error("update --bus ecat0 --label ecat0:1=x");
  expect_usage_error("update --bus ecat0 --force");
  expect_usage_error("update --bus ecat0 --pass-when-in-use");
  expect_usage_error("write --bus ecat0 --label ecat0:1=x");
}

TEST(BusRecordCommandLine, RefusesWhatItDoesNotKnow)
{
  expect_usage_error("");
  expect_usage_error("--bus ecat0");
  expect_usage_error("record --bus ecat0");
  expect_usage_error("validate --bus ecat0 --unknown");
  expect_usage_error("validate --bus");
  expect_usage_error("validate --bus ecat0 --record");
  expect_usage_error("validate ecat0");
  expect_usage_error("validate update --bus ecat0");
  expect_usage_error("validate --verb write --bus ecat0");
  expect_usage_error("validate --verb update --bus ecat0");
  expect_usage_error("validate --bus --force");
  expect_usage_error("validate --label -x:1=a");
}

TEST(BusRecordCommandLine, RefusesAValueOnAFlag)
{
  expect_usage_error("write --bus ecat0 --force=false");
  expect_usage_error("write --bus ecat0 --force=true");
  expect_usage_error("validate --bus ecat0 --pass-when-in-use=false");
}

TEST(BusRecordCommandLine, RefusesAnOptionOrNothingAsTheRecord)
{
  expect_usage_error("write --bus ecat0 --record --force");
  EXPECT_THROW(parse_command_line({ "write", "--bus", "ecat0", "--record", "" }), UsageError);
}

TEST(BusRecordCommandLine, NamesAnOptionGivenAsTheVerb)
{
  try {
    parse_command_line({ "--bus", "ecat0", "validate" });
    FAIL();
  } catch (const UsageError& error) {
    EXPECT_EQ(std::string(error.what()), "'--bus' is not a verb, expected write, validate or update");
  }
}

TEST(BusRecordCommandLine, GivesTheThreeUsageLines)
{
  EXPECT_EQ(usage(), "bus_record write --bus <interface> [--record <file>] [--force]\n"
                     "bus_record update --bus <interface> [--record <file>]\n"
                     "bus_record validate [--bus <interface>]... [--record <file>] [--label "
                     "<bus>:<position>=<text>]... "
                     "[--pass-when-in-use]\n");
}

TEST_F(BusRecordRun, ValidateEqual)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_for({ drive_at(1, "A"), drive_at(2, "B") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: matches " + file_.string() + "\n");
  EXPECT_EQ(result.err, "");
}

TEST_F(BusRecordRun, ValidateEqualWithOneWarning)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_for({ drive_at(1, "A", 2), drive_at(2, "B") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: matches " + file_.string() +
                            ", with 1 warning\nbus_record update --bus ecat0 --record " + file_.string() +
                            " brings the record up to date\n");
  EXPECT_EQ(result.err, "warning: position 1: revision 0x00000002, recorded 0x00000001\n");
}

TEST_F(BusRecordRun, ValidateEqualWithAWarningOnOneStream)
{
  write_record(file_, record_of("ecat0"));
  std::ostringstream both;
  const int code = run(command(Verb::Validate), environment_for({ drive_at(1, "A", 2), drive_at(2, "B") }), both, both);
  EXPECT_EQ(code, 0);
  EXPECT_EQ(both.str(), "ecat0: matches " + file_.string() +
                            ", with 1 warning\n"
                            "warning: position 1: revision 0x00000002, recorded 0x00000001\n"
                            "bus_record update --bus ecat0 --record " +
                            file_.string() + " brings the record up to date\n");
}

TEST_F(BusRecordRun, ValidateEqualWithTwoWarnings)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_for({ drive_at(1, "A", 2), drive_at(2, "B", 3) }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: matches " + file_.string() +
                            ", with 2 warnings\nbus_record update --bus ecat0 --record " + file_.string() +
                            " brings the record up to date\n");
  EXPECT_EQ(result.err, "warning: position 1: revision 0x00000002, recorded 0x00000001\n"
                        "warning: position 2: revision 0x00000003, recorded 0x00000001\n");
}

TEST_F(BusRecordRun, ValidateDifferentByOneDifference)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_for({ drive_at(1, "A"), drive_at(2, "X") }));
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "ecat0: 1 difference from " + file_.string() + "\nposition 2: serial X, recorded B\n");
  EXPECT_EQ(result.err, "");
}

TEST_F(BusRecordRun, ValidateDifferentByTwoDifferencesAndAWarning)
{
  write_record(file_, record_of("ecat0"));
  auto command_with_label = command(Verb::Validate);
  command_with_label.labels["ecat0"][2] = "arm/elbow";
  const auto result = run_with(command_with_label, environment_for({ drive_at(1, "X", 2), drive_at(2, "Y") }));
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "ecat0: 2 differences from " + file_.string() +
                            "\nposition 1: serial X, recorded A\nposition 2 (arm/elbow): serial Y, recorded B\n");
  EXPECT_EQ(result.err, "");
}

TEST_F(BusRecordRun, ValidateDifferentPrintsTheWarningsAfterTheDifferences)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_for({ drive_at(1, "A", 2), drive_at(2, "X") }));
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "ecat0: 1 difference from " + file_.string() + "\nposition 2: serial X, recorded B\n");
  EXPECT_EQ(result.err, "warning: position 1: revision 0x00000002, recorded 0x00000001\n");
}

TEST_F(BusRecordRun, ValidateWhenNoDeviceAnswers)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_for({}));
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "ecat0: 1 difference from " + file_.string() +
                            "\n0 devices answer, 2 recorded\nrun ecat_ports ecat0 to see the ports\n");
  EXPECT_EQ(result.err, "");
}

TEST_F(BusRecordRun, ValidateWhenOneDeviceAnswers)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_for({ drive_at(1, "A") }));
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "ecat0: 1 difference from " + file_.string() + "\n1 device answers, 2 recorded\n");
}

TEST_F(BusRecordRun, ReportsAMissingRecord)
{
  for (const auto verb : { Verb::Validate, Verb::Update }) {
    const auto result = run_with(command(verb), environment_failing_any_scan());
    EXPECT_EQ(result.code, 2);
    EXPECT_EQ(result.out, "");
    EXPECT_EQ(result.err, "ecat0: no record at " + file_.string() + "\n");
  }
}

TEST_F(BusRecordRun, ReportsTheRecordOfAnotherInterface)
{
  write_record(file_, record_of("ecat1"));
  for (const auto verb : { Verb::Validate, Verb::Update }) {
    const auto result = run_with(command(verb), environment_failing_any_scan());
    EXPECT_EQ(result.code, 2);
    EXPECT_EQ(result.out, "");
    EXPECT_EQ(result.err, "ecat0: " + file_.string() + " is the record of ecat1\n");
  }
}

TEST_F(BusRecordRun, ReportsARecordThatCannotBeRead)
{
  std::ofstream(file_) << "not a record";
  const auto result = run_with(command(Verb::Validate), environment_failing_any_scan());
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: " + file_.string() + ": not a bus record\n");
}

TEST_F(BusRecordRun, ReportsAScanThatFailed)
{
  write_record(file_, record_of("ecat0"));
  Environment environment = environment_for({});
  environment.scan = [](const std::string&) -> std::vector<Device> { throw BusScanError("cannot open the socket"); };
  for (const auto verb : { Verb::Validate, Verb::Update, Verb::Write }) {
    auto failing = command(verb);
    failing.force = true;
    const auto result = run_with(failing, environment);
    EXPECT_EQ(result.code, 2);
    EXPECT_EQ(result.out, "");
    EXPECT_EQ(result.err, "ecat0: cannot open the socket\n");
  }
}

TEST_F(BusRecordRun, ReportsABusThatCannotBeChecked)
{
  write_record(file_, record_of("ecat0"));
  Environment environment = environment_for({ drive_at(1, "A"), drive_at(2, "B") });
  environment.in_use = [](const std::string&) -> bool { throw BusScanError("/proc/net/packet cannot be read"); };
  environment.scan = [](const std::string&) -> std::vector<Device> {
    ADD_FAILURE() << "scanned a bus that cannot be checked";
    return {};
  };
  const auto result = run_with(command(Verb::Validate), environment);
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: /proc/net/packet cannot be read\n");
}

TEST_F(BusRecordRun, ReportsABusInUse)
{
  write_record(file_, record_of("ecat0"));
  for (const auto verb : { Verb::Validate, Verb::Update, Verb::Write }) {
    const auto result = run_with(command(verb), environment_for({ drive_at(1, "A") }, true));
    EXPECT_EQ(result.code, 2);
    EXPECT_EQ(result.out, "");
    EXPECT_EQ(result.err, "ecat0: in use by another EtherCAT master\n");
  }
}

TEST_F(BusRecordRun, PassesABusInUseWhenAsked)
{
  auto passing = command(Verb::Validate);
  passing.pass_when_in_use = true;
  const auto result = run_with(passing, environment_for({}, true));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: in use by another EtherCAT master, not checked\n");
  EXPECT_EQ(result.err, "");
}

TEST_F(BusRecordRun, NeverScansABusInUse)
{
  write_record(file_, record_of("ecat0"));
  Environment environment = environment_for({}, true);
  environment.scan = [](const std::string&) -> std::vector<Device> {
    ADD_FAILURE() << "scanned a bus in use";
    return {};
  };
  auto passing = command(Verb::Validate);
  passing.pass_when_in_use = true;
  run_with(passing, environment);
  run_with(command(Verb::Validate), environment);
  run_with(command(Verb::Update), environment);
  auto forcing = command(Verb::Write);
  forcing.force = true;
  run_with(forcing, environment);
}

TEST_F(BusRecordRun, ChecksTheBusInUseBeforeTheRecord)
{
  auto passing = command(Verb::Validate);
  passing.pass_when_in_use = true;
  const auto result = run_with(passing, environment_for({}, true));
  EXPECT_EQ(result.code, 0);
  EXPECT_FALSE(std::filesystem::exists(file_));
}

TEST_F(BusRecordRun, TakesTheHighestCodeOfSeveralBuses)
{
  write_record(file_, record_of("ecat0"));
  auto both = command(Verb::Validate);
  both.buses = { "ecat0", "ecat1" };
  const auto result = run_with(both, environment_for({ drive_at(1, "A"), drive_at(2, "B") }));
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "ecat0: matches " + file_.string() + "\n");
  EXPECT_EQ(result.err, "ecat1: " + file_.string() + " is the record of ecat0\n");

  const auto different = run_with(both, environment_for({ drive_at(1, "X"), drive_at(2, "B") }));
  EXPECT_EQ(different.code, 2);
  EXPECT_EQ(different.out, "ecat0: 1 difference from " + file_.string() + "\nposition 1: serial X, recorded A\n");

  auto only_different = command(Verb::Validate);
  only_different.buses = { "ecat0", "ecat0" };
  EXPECT_EQ(run_with(only_different, environment_for({ drive_at(1, "X"), drive_at(2, "B") })).code, 1);
}

TEST_F(BusRecordRun, WritesTheRecordOfTheBus)
{
  const auto result = run_with(command(Verb::Write), environment_for({ drive_at(1, "A"), junction_at(2) }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 2 devices, 1 drive, written to " + file_.string() +
                            "\nposition 2: no serial, compared by vendor and product only\n");
  EXPECT_EQ(result.err, "");
  const BusRecord written = read_record(file_);
  EXPECT_EQ(written.format, 1);
  EXPECT_EQ(written.bus, "ecat0");
  EXPECT_EQ(written.written, now_text);
  ASSERT_EQ(written.devices.size(), 2U);
  EXPECT_EQ(written.devices[0].drive->serial, "A");
  EXPECT_FALSE(written.devices[1].drive.has_value());
}

TEST_F(BusRecordRun, WritesWithoutAnyNoteWhenAllDrivesHaveOneSerial)
{
  const auto result = run_with(command(Verb::Write), environment_for({ drive_at(1, "A"), drive_at(2, "B") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 2 devices, 2 drives, written to " + file_.string() + "\n");
}

TEST_F(BusRecordRun, CountsOneDeviceInTheSingular)
{
  const auto result = run_with(command(Verb::Write), environment_for({ junction_at(1) }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 1 device, 0 drives, written to " + file_.string() +
                            "\nposition 1: no serial, compared by vendor and product only\n");
}

TEST_F(BusRecordRun, CountsSeveralDevicesWithOneDrive)
{
  std::vector<Device> found{ drive_at(1, "A") };
  for (std::uint16_t position = 2; position <= 24; ++position) {
    found.push_back(junction_at(position));
  }
  const auto result = run_with(command(Verb::Write), environment_for(found));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out.rfind("ecat0: 24 devices, 1 drive, written to " + file_.string() + "\n", 0), 0U);
}

TEST_F(BusRecordRun, NotesTwoDrivesWithOneSerial)
{
  const auto result = run_with(command(Verb::Write), environment_for({ drive_at(1, "S"), drive_at(2, "S") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 2 devices, 2 drives, written to " + file_.string() +
                            "\npositions 1 and 2 give the same serial S\n");
}

TEST_F(BusRecordRun, NotesThreeDrivesWithOneSerialAndEachSerialOnce)
{
  const auto result = run_with(
      command(Verb::Write),
      environment_for({ drive_at(1, "S"), drive_at(2, "T"), drive_at(3, "S"), drive_at(4, "T"), drive_at(5, "S") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 5 devices, 5 drives, written to " + file_.string() +
                            "\npositions 1, 3 and 5 give the same serial S\npositions 2 and 4 give the same serial "
                            "T\n");
}

TEST_F(BusRecordRun, RefusesToReplaceARecordWithoutForce)
{
  write_record(file_, record_of("ecat0"));
  const std::string before = text_of(file_);
  const auto result = run_with(command(Verb::Write), environment_failing_any_scan());
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: " + file_.string() + " exists, use --force to replace it\n");
  EXPECT_EQ(text_of(file_), before);
}

TEST_F(BusRecordRun, ReplacesARecordWithForce)
{
  write_record(file_, record_of("ecat0"));
  auto forcing = command(Verb::Write);
  forcing.force = true;
  const auto result = run_with(forcing, environment_for({ drive_at(1, "X") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 1 device, 1 drive, written to " + file_.string() + "\n");
  EXPECT_EQ(read_record(file_).devices.at(0).drive->serial, "X");
  EXPECT_TRUE(std::filesystem::exists(file_.string() + ".previous"));
}

TEST_F(BusRecordRun, WritesNothingWhenNoDeviceAnswers)
{
  const auto result = run_with(command(Verb::Write), environment_for({}));
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: no device answers, nothing written\nrun ecat_ports ecat0 to see the ports\n");
  EXPECT_FALSE(std::filesystem::exists(file_));
}

TEST_F(BusRecordRun, ReportsARecordThatCannotBeWritten)
{
  auto into_nothing = command(Verb::Write);
  into_nothing.record = directory_ / "missing" / "record.yaml";
  const auto result = run_with(into_nothing, environment_for({ drive_at(1, "A") }));
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: " + into_nothing.record->string() + ": cannot be written: No such file or directory\n");
}

TEST_F(BusRecordRun, ValidateWaitsForABusThatIsNotReady)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Validate), environment_not_ready());
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: Devices did not reach 'PRE_OP' state\n");
}

TEST_F(BusRecordRun, WriteWaitsForABusThatIsNotReady)
{
  const auto result = run_with(command(Verb::Write), environment_not_ready());
  EXPECT_EQ(result.code, 1);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: Devices did not reach 'PRE_OP' state\n");
  EXPECT_FALSE(std::filesystem::exists(file_));
}

TEST_F(BusRecordRun, UpdateRefusesABusThatIsNotReady)
{
  write_record(file_, record_of("ecat0"));
  const std::string before = text_of(file_);
  const auto result = run_with(command(Verb::Update), environment_not_ready());
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: Devices did not reach 'PRE_OP' state\n");
  EXPECT_EQ(text_of(file_), before);
}

TEST_F(BusRecordRun, CannotCheckACommandWithoutABus)
{
  auto without_bus = command(Verb::Validate);
  without_bus.buses.clear();
  const auto result = run_with(without_bus, environment_failing_any_scan());
  EXPECT_EQ(result.code, 2);
}

TEST_F(BusRecordRun, UpdateWhenNoDeviceAnswers)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Update), environment_for({}));
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: not updated\n0 devices answer, 2 recorded\nrun ecat_ports ecat0 to see the ports\n");
}

TEST_F(BusRecordRun, TakesAFlashedDriveFromValidateToUpdate)
{
  write_record(file_, record_of("ecat0"));
  auto flashed = drive_at(2, "B");
  flashed.name = "Other";
  flashed.product_code = 0x4321;
  const auto environment = environment_for({ drive_at(1, "A"), flashed });
  const std::string product_line = "position 2: vendor 0x0000abcd product 0x00004321, recorded vendor 0x0000abcd "
                                   "product 0x00001234\n";

  const auto validated = run_with(command(Verb::Validate), environment);
  EXPECT_EQ(validated.code, 0);
  EXPECT_EQ(validated.out, "ecat0: matches " + file_.string() +
                               ", with 2 warnings\nbus_record update --bus ecat0 --record " + file_.string() +
                               " brings the record up to date\n");
  EXPECT_EQ(validated.err, "warning: " + product_line + "warning: position 2: name Other, recorded DuaDrive\n");

  const auto updated = run_with(command(Verb::Update), environment);
  EXPECT_EQ(updated.code, 0);
  EXPECT_EQ(updated.out, "ecat0: 2 changes written to " + file_.string() +
                             "\nposition 2: vendor 0x0000abcd product 0x00004321 replaces vendor 0x0000abcd product "
                             "0x00001234\nposition 2: name Other replaces DuaDrive\n");
  EXPECT_EQ(updated.err, "");

  const auto again = run_with(command(Verb::Validate), environment);
  EXPECT_EQ(again.code, 0);
  EXPECT_EQ(again.out, "ecat0: matches " + file_.string() + "\n");
  EXPECT_EQ(again.err, "");
}

TEST_F(BusRecordRun, UpdatesOneChange)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Update), environment_for({ drive_at(1, "A"), drive_at(2, "X") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 1 change written to " + file_.string() + "\nposition 2: serial X replaces B\n");
  EXPECT_EQ(result.err, "");
  const BusRecord updated = read_record(file_);
  EXPECT_EQ(updated.devices.at(1).drive->serial, "X");
  EXPECT_EQ(updated.written, now_text);
  EXPECT_EQ(updated.bus, "ecat0");
}

TEST_F(BusRecordRun, UpdatesSeveralChanges)
{
  write_record(file_, record_of("ecat0"));
  const auto result = run_with(command(Verb::Update), environment_for({ drive_at(1, "Y"), drive_at(2, "X") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: 2 changes written to " + file_.string() +
                            "\nposition 1: serial Y replaces A\nposition 2: serial X replaces B\n");
}

TEST_F(BusRecordRun, LeavesTheFileAloneWhenNothingChanged)
{
  write_record(file_, record_of("ecat0"));
  const std::string before = text_of(file_);
  const auto result = run_with(command(Verb::Update), environment_for({ drive_at(1, "A"), drive_at(2, "B") }));
  EXPECT_EQ(result.code, 0);
  EXPECT_EQ(result.out, "ecat0: nothing to update\n");
  EXPECT_EQ(result.err, "");
  EXPECT_EQ(text_of(file_), before);
  EXPECT_FALSE(std::filesystem::exists(file_.string() + ".previous"));
}

TEST_F(BusRecordRun, RefusesAnUpdateTheRulesRefuse)
{
  write_record(file_, record_of("ecat0"));
  const std::string before = text_of(file_);
  const auto result = run_with(command(Verb::Update), environment_for({ drive_at(1, "A") }));
  EXPECT_EQ(result.code, 2);
  EXPECT_EQ(result.out, "");
  EXPECT_EQ(result.err, "ecat0: not updated\n1 device answers, 2 recorded\n");
  EXPECT_EQ(text_of(file_), before);
}
