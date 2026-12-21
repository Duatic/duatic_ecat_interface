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

#include <array>
#include <memory>

#include "duatic_ecat_interface/ethercat_bus.hpp"
#include "duatic_ecat_interface/ethercat_device.hpp"
#include "duatic_ecat_interface/exceptions.hpp"

#include "fake_backend.hpp"

using namespace duatic::ecat_interface;  // NOLINT(build/namespaces)
using test::FakeBackend;

namespace
{
constexpr int expected_wkc = FakeBackend::expected_working_counter;
constexpr std::size_t max_invalid_cycles = 3;

class ProcessData : public ::testing::Test
{
protected:
  void SetUp() override
  {
    EthercatBus::Parameters params;
    params.interface = "fake";
    params.max_consecutive_invalid_cycles = max_invalid_cycles;
    // Validity is tracked independent of the optional diagnostics
    params.diagnostics = DiagnosticsOptions(DiagnosticsLevel::Off);
    bus_ = std::make_unique<EthercatBus>(params);
    fake_ = FakeBackend::last;
    bus_->initialize();
    device_ = bus_->acquire_device(1);
    bus_->startup();
    bus_->activate();
  }

  void make_operational()
  {
    bus_->update_service();
  }

  // Runs one cycle with the given working counter, the frame carries `input` for every device
  void cycle(const int wkc, const uint8_t input, const bool inputs_valid = true)
  {
    fake_->queue_cycle(FakeBackend::Cycle{ .working_counter = wkc, .input = input, .inputs_valid = inputs_valid });
    bus_->update_rt();
  }

  uint8_t input() const
  {
    std::array<uint8_t, 1> data{};
    device_->get_generic_tx_pdo(data);
    return data[0];
  }

  BusStatus bus_status()
  {
    return bus_->diagnostics().bus;
  }

  std::unique_ptr<EthercatBus> bus_;
  FakeBackend* fake_{ nullptr };
  EthercatDevicePtr device_;
};

class InvalidCycle : public ProcessData, public ::testing::WithParamInterface<int>
{
};
}  // namespace

TEST_F(ProcessData, ValidCyclesDeliverInputs)
{
  make_operational();
  const auto before = device_->get_last_tx_pdo_read_time();
  cycle(expected_wkc, 0x11);
  EXPECT_EQ(input(), 0x11);
  EXPECT_GT(device_->get_last_tx_pdo_read_time(), before);
  cycle(expected_wkc, 0x12);
  EXPECT_EQ(input(), 0x12);
  EXPECT_EQ(bus_status().invalid_cycles, 0U);
}

TEST_P(InvalidCycle, NeverReachesTheDevices)
{
  make_operational();
  cycle(expected_wkc, 0x11);
  const auto last_valid_read = device_->get_last_tx_pdo_read_time();

  cycle(GetParam(), 0x22);

  EXPECT_EQ(input(), 0x11);
  EXPECT_EQ(device_->get_last_tx_pdo_read_time(), last_valid_read);
  EXPECT_EQ(bus_status().invalid_cycles, 1U);
  EXPECT_EQ(bus_status().consecutive_invalid_cycles, 1U);
  EXPECT_FALSE(bus_status().process_data_fault);
}

// Too low, too high, no response at all, frame lost (SOEM EC_NOFRAME)
INSTANTIATE_TEST_SUITE_P(WorkingCounter, InvalidCycle, ::testing::Values(expected_wkc - 1, expected_wkc + 1, 0, -1));

TEST_F(ProcessData, ValidCycleAfterInvalidOnesDeliversAgain)
{
  make_operational();
  cycle(expected_wkc - 1, 0x22);
  cycle(expected_wkc, 0x33);
  EXPECT_EQ(input(), 0x33);
  EXPECT_EQ(bus_status().consecutive_invalid_cycles, 0U);
  EXPECT_EQ(bus_status().invalid_cycles, 1U);
}

TEST_F(ProcessData, TooManyInvalidCyclesInARowFaultTheBusUntilAValidCycle)
{
  make_operational();
  cycle(expected_wkc, 0x11);
  for (std::size_t i = 0; i < max_invalid_cycles; ++i) {
    EXPECT_NO_THROW(cycle(expected_wkc + 1, 0x22));
  }
  EXPECT_FALSE(bus_status().process_data_fault);

  EXPECT_THROW(cycle(expected_wkc + 1, 0x22), BackendError);
  EXPECT_TRUE(bus_status().process_data_fault);
  EXPECT_EQ(bus_status().consecutive_invalid_cycles, max_invalid_cycles + 1);
  EXPECT_EQ(input(), 0x11);

  // The process data keeps being exchanged while faulted
  const auto exchanged = fake_->exchanged_cycles();
  EXPECT_THROW(cycle(expected_wkc + 1, 0x22), BackendError);
  EXPECT_EQ(fake_->exchanged_cycles(), exchanged + 1);
  EXPECT_TRUE(bus_status().process_data_fault);
  EXPECT_EQ(input(), 0x11);

  EXPECT_NO_THROW(cycle(expected_wkc, 0x33));
  EXPECT_FALSE(bus_status().process_data_fault);
  EXPECT_EQ(bus_status().consecutive_invalid_cycles, 0U);
  EXPECT_EQ(input(), 0x33);

  // A new fault needs the full count of invalid cycles again
  for (std::size_t i = 0; i < max_invalid_cycles; ++i) {
    EXPECT_NO_THROW(cycle(expected_wkc + 1, 0x22));
  }
  EXPECT_THROW(cycle(expected_wkc + 1, 0x22), BackendError);
}

TEST_F(ProcessData, ValidCycleResetsTheCountTowardsTheFault)
{
  make_operational();
  for (int round = 0; round < 3; ++round) {
    for (std::size_t i = 0; i < max_invalid_cycles; ++i) {
      cycle(expected_wkc - 1, 0x22);
    }
    EXPECT_NO_THROW(cycle(expected_wkc, 0x33));
  }
  EXPECT_FALSE(bus_status().process_data_fault);
  EXPECT_EQ(bus_status().invalid_cycles, 3 * max_invalid_cycles);
}

// Devices still in SafeOp do not process their outputs, so the working counter is short until all are Operational
TEST_F(ProcessData, WhileActivatingInputsArePassedOnAndDoNotFault)
{
  for (std::size_t i = 0; i < 2 * max_invalid_cycles; ++i) {
    EXPECT_NO_THROW(cycle(expected_wkc - 1, 0x44));
  }
  EXPECT_EQ(input(), 0x44);
  EXPECT_FALSE(bus_status().process_data_fault);
  EXPECT_EQ(bus_status().consecutive_invalid_cycles, 0U);
  EXPECT_EQ(bus_status().invalid_cycles, 2 * max_invalid_cycles);

  // Once operational the gating applies
  make_operational();
  cycle(expected_wkc - 1, 0x55);
  EXPECT_EQ(input(), 0x44);
}

// Inputs that did not arrive, as before the first frame returns, never reach the devices
TEST_F(ProcessData, WhileActivatingIncompleteInputsDoNotReachTheDevices)
{
  const auto before = device_->get_last_tx_pdo_read_time();
  cycle(0, 0x44, false);
  EXPECT_EQ(input(), 0x00);
  EXPECT_EQ(device_->get_last_tx_pdo_read_time(), before);
  EXPECT_FALSE(bus_status().process_data_fault);

  cycle(expected_wkc - 1, 0x55, true);
  EXPECT_EQ(input(), 0x55);
  EXPECT_GT(device_->get_last_tx_pdo_read_time(), before);
}

TEST(BusLifetime, PreShutdownHooksRunWithTheBusAttached)
{
  EthercatBus::Parameters params;
  params.interface = "fake";
  auto bus = std::make_unique<EthercatBus>(params);
  bus->initialize();
  const auto device = bus->acquire_device(1);
  bool hook_ran = false;
  bool detached = false;
  device->register_hooks(EthercatDevice::Hooks{ .on_pre_shutdown = [&] {
    hook_ran = true;
    try {
      device->change_device_state(EthercatDeviceState::PreOp, false);
    } catch (const std::invalid_argument&) {
      detached = true;
    } catch (const std::logic_error&) {
      // The fake backend does not support state changes, reaching it is enough
    }
  } });
  bus.reset();
  EXPECT_TRUE(hook_ran);
  EXPECT_FALSE(detached);
}
