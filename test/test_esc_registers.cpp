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

#include <cstdint>

#include "duatic_ecat_interface/internal/soem/esc_registers.hpp"

using namespace duatic::ecat_interface::internal::soem;  // NOLINT(build/namespaces)

namespace
{
// The register as the device holds it: the activate register is bit 0 of the third flag byte
ec_smt make_sync_manager(const uint16 start, const uint16 length, const bool active)
{
  ec_smt sm{};
  sm.StartAddr = htoes(start);
  sm.SMlength = htoes(length);
  sm.SMflags = htoel(static_cast<uint32>(active ? 0x00010064 : 0x00000064));
  return sm;
}

ec_fmmut make_fmmu(const uint32 logical_start, const uint16 length, const uint16 physical_start, const uint8 active)
{
  ec_fmmut fmmu{};
  fmmu.LogStart = htoel(logical_start);
  fmmu.LogLength = htoes(length);
  fmmu.PhysStart = htoes(physical_start);
  fmmu.FMMUactive = active;
  return fmmu;
}
}  // namespace

TEST(EscRegisters, SyncManagerActiveIsTheActivateRegisterBit)
{
  EXPECT_TRUE(sync_manager_active(make_sync_manager(0x1000, 128, true)));
  EXPECT_FALSE(sync_manager_active(make_sync_manager(0x1000, 128, false)));
}

TEST(EscRegisters, EqualSyncManagersDoNotMismatch)
{
  EXPECT_FALSE(sync_manager_mismatch(2, make_sync_manager(0x1000, 128, true), make_sync_manager(0x1000, 128, true)));
}

TEST(EscRegisters, SyncManagerMismatchNamesBothSides)
{
  const auto mismatch =
      sync_manager_mismatch(3, make_sync_manager(0x1100, 64, true), make_sync_manager(0x1000, 128, true));
  ASSERT_TRUE(mismatch);
  EXPECT_EQ(*mismatch, "SM3 is 0x1100/64 (active) after configuring 0x1000/128 (active)");
}

TEST(EscRegisters, InactiveSyncManagerIsAMismatch)
{
  const auto mismatch =
      sync_manager_mismatch(0, make_sync_manager(0x1000, 128, false), make_sync_manager(0x1000, 128, true));
  ASSERT_TRUE(mismatch);
  EXPECT_EQ(*mismatch, "SM0 is 0x1000/128 (inactive) after configuring 0x1000/128 (active)");
}

TEST(EscRegisters, EqualFmmusDoNotMismatch)
{
  EXPECT_FALSE(fmmu_mismatch(0, make_fmmu(0x10000, 16, 0x1100, 1), make_fmmu(0x10000, 16, 0x1100, 1)));
}

TEST(EscRegisters, FmmuMismatchNamesBothSides)
{
  const auto mismatch = fmmu_mismatch(1, make_fmmu(0x10010, 16, 0x1100, 0), make_fmmu(0x10000, 8, 0x1100, 1));
  ASSERT_TRUE(mismatch);
  EXPECT_EQ(*mismatch, "FMMU1 is logical 0x10010/16 physical 0x1100 active 0 after configuring logical 0x10000/8 "
                       "physical 0x1100 "
                       "active 1");
}

TEST(EscRegisters, Sync0MatchesWhenActivatedWithTheWrittenCycle)
{
  EXPECT_FALSE(sync0_mismatch(sync0_activation, htoel(1000000U), 1000000U));
}

TEST(EscRegisters, Sync0ActivationMismatch)
{
  const auto mismatch = sync0_mismatch(0, htoel(1000000U), 1000000U);
  ASSERT_TRUE(mismatch);
  EXPECT_EQ(*mismatch, "SYNC0 activation (0x0981) reads 0x0 but 0x3 was written");
}

TEST(EscRegisters, Sync0CycleMismatch)
{
  const auto mismatch = sync0_mismatch(sync0_activation, htoel(2000000U), 1000000U);
  ASSERT_TRUE(mismatch);
  EXPECT_EQ(*mismatch, "SYNC0 cycle time (0x09A0) reads 0x1e8480 but 0xf4240 was written");
}
