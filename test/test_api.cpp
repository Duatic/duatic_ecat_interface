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

#include <type_traits>
#include <utility>

#include "duatic_ecat_interface/ethercat_bus.hpp"
#include "duatic_ecat_interface/ethercat_device.hpp"
#include "duatic_ecat_interface/exceptions.hpp"

using namespace duatic::ecat_interface;  // NOLINT(build/namespaces)

// Typed register writes report the working counter like every other write
static_assert(std::is_same_v<decltype(std::declval<EthercatBus&>().register_write<uint32_t>(
                                 DeviceId{}, RegisterAddress{}, uint32_t{})),
                             RegisterWriteResult>);

// Devices are only created by the bus, and only the bus triggers their hooks
static_assert(!std::is_constructible_v<EthercatDevice, EthercatBus*, DeviceInfo>);

template <typename Device>
concept HookTriggersAccessible = requires(Device& device)
{
  device.on_startup();
  device.on_pdo_configured(std::size_t{}, std::size_t{});
};

static_assert(!HookTriggersAccessible<EthercatDevice>);

TEST(Exceptions, RuntimeErrorsShareTheLibraryBase)
{
  EXPECT_THROW(throw BackendError("backend"), EthercatError);
  EXPECT_THROW(throw DeviceNotFound("device"), EthercatError);
  EXPECT_THROW(throw DeviceConfigurationError("configuration"), EthercatError);
  EXPECT_THROW(throw ExecutorError("executor"), EthercatError);
  // Existing handlers of std::runtime_error keep catching them
  EXPECT_THROW(throw EthercatError("base"), std::runtime_error);
}

TEST(Exceptions, StartFailuresAreBackendErrors)
{
  EXPECT_THROW(throw NoDevicesFound("none"), BackendError);
  EXPECT_THROW(throw TransitionTimeout("timeout"), BackendError);
  EXPECT_THROW(throw TransitionRefused("refused"), BackendError);
  EXPECT_THROW(throw MasterInUse("in use"), BackendError);

  const TransitionRefused refused("Devices refused the 'PRE_OP' state", Backend::SOEM, 22);
  EXPECT_STREQ(refused.std::runtime_error::what(), "Devices refused the 'PRE_OP' state");
  EXPECT_EQ(refused.get_backend(), Backend::SOEM);
  EXPECT_EQ(refused.get_error_code(), 22);
}

TEST(ALStatusCode, IsDecodedByItsOwnFunction)
{
  // Named function instead of a to_string overload, which would also match any other uint16_t (DeviceId, SDOIndex)
  EXPECT_EQ(al_status_code_to_string(0x001A), "Synchronization error");
}

TEST(Backend, SoemIsTheDefault)
{
  EXPECT_EQ(EthercatBus::Parameters{}.backend, Backend::SOEM);
  const EthercatBus bus(EthercatBus::Parameters{ .interface = "unused" });
  EXPECT_EQ(bus.used_backend(), Backend::SOEM);
}

#ifdef DUATIC_ECAT_WITH_ETHERLAB
TEST(Backend, EtherlabIsCompiledIn)
{
  // The master is only requested in initialize()
  const EthercatBus bus(EthercatBus::Parameters{ .backend = Backend::Etherlab, .interface = "unused" });
  EXPECT_EQ(bus.used_backend(), Backend::Etherlab);
}
#endif

TEST(Backend, SelectingABackendNotCompiledInThrows)
{
#ifdef DUATIC_ECAT_WITH_ETHERLAB
  const auto not_compiled_in = { Backend::Unknown };
#else
  const auto not_compiled_in = { Backend::Etherlab, Backend::Unknown };
#endif
  for (const auto backend : not_compiled_in) {
    try {
      EthercatBus bus(EthercatBus::Parameters{ .backend = backend, .interface = "unused" });
      ADD_FAILURE() << "Constructing a bus on " << backend << " did not throw";
    } catch (const BackendError& error) {
      EXPECT_EQ(error.get_backend(), backend);
    }
  }
}
