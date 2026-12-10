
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
#include <soem_vendor/ethercat.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>

#include "duatic_ecat_interface/internal/soem/soem_context.hpp"
#include "duatic_ecat_interface/priority_inheriting_mutex.hpp"

using duatic::ecat_interface::PriorityInheritingMutex;
using duatic::ecat_interface::internal::soem::register_bus_token;

namespace
{

/// Records the calls of the bus lock hooks
struct HookCalls
{
  int locks = 0;
  int unlocks = 0;
  int depth = 0;
  int max_depth = 0;
};

/// Bus lock hook that counts a lock
void count_lock(void* arg)
{
  auto* calls = static_cast<HookCalls*>(arg);
  calls->locks++;
  calls->depth++;
  calls->max_depth = std::max(calls->max_depth, calls->depth);
}

/// Bus lock hook that counts an unlock
void count_unlock(void* arg)
{
  auto* calls = static_cast<HookCalls*>(arg);
  calls->unlocks++;
  calls->depth--;
}

/// A SOEM port without a socket and without redundancy: every send and receive fails at once, so a datagram retries
/// until its timeout
struct OfflinePort
{
  ecx_portt port{};

  OfflinePort()
  {
    port.sockhandle = -1;
    port.stack.sock = &port.sockhandle;
    port.stack.txbuf = &port.txbuf;
    port.stack.txbuflength = &port.txbuflength;
    port.stack.tempbuf = &port.tempinbuf;
    port.stack.rxbuf = &port.rxbuf;
    port.stack.rxbufstat = &port.rxbufstat;
    port.stack.rxsa = &port.rxsa;
    pthread_mutex_init(&port.getindex_mutex, nullptr);
    pthread_mutex_init(&port.tx_mutex, nullptr);
    pthread_mutex_init(&port.rx_mutex, nullptr);
  }

  ~OfflinePort()
  {
    ecx_setbuslock(&port, nullptr, nullptr, nullptr);
    pthread_mutex_destroy(&port.getindex_mutex);
    pthread_mutex_destroy(&port.tx_mutex);
    pthread_mutex_destroy(&port.rx_mutex);
  }

  /// Reads a register with a datagram that never gets a reply
  int read_register(const int timeout_us)
  {
    uint16_t value = 0;
    return ecx_FPRD(&port, 0x1001, 0x0130, sizeof(value), &value, timeout_us);
  }
};

}  // namespace

TEST(BusToken, DatagramHoldsTheLockPerAttempt)
{
  OfflinePort offline;
  HookCalls calls;
  ASSERT_EQ(ecx_setbuslock(&offline.port, count_lock, count_unlock, &calls), 1);

  EXPECT_EQ(offline.read_register(20000), EC_NOFRAME);

  EXPECT_EQ(calls.locks, calls.unlocks);
  EXPECT_EQ(calls.depth, 0);
  EXPECT_EQ(calls.max_depth, 1);
  // One lock drains late replies, every attempt takes its own. Uncapped, 20 ms allow at most 10 attempts of 2 ms.
  EXPECT_GT(calls.locks, 1 + 10);
}

TEST(BusToken, ClearedHooksAreNotCalled)
{
  OfflinePort offline;
  HookCalls calls;
  ASSERT_EQ(ecx_setbuslock(&offline.port, count_lock, count_unlock, &calls), 1);
  ASSERT_EQ(ecx_setbuslock(&offline.port, nullptr, nullptr, nullptr), 1);

  EXPECT_EQ(offline.read_register(1000), EC_NOFRAME);

  EXPECT_EQ(calls.locks, 0);
  EXPECT_EQ(calls.unlocks, 0);
}

TEST(BusToken, HolderMayAllocateAnIndexWhileOthersWait)
{
  OfflinePort offline;
  PriorityInheritingMutex token{ PriorityInheritingMutex::Recursive{} };
  ASSERT_TRUE(register_bus_token(offline.port, token));

  std::atomic<bool> read_done{ false };
  std::thread reader;
  {
    // As around the process data exchange, where ecx_send_processdata() allocates indices
    std::lock_guard<PriorityInheritingMutex> bus_lock(token);
    reader = std::thread([&] {
      offline.read_register(1000);
      read_done = true;
    });
    const int idx = ecx_getindex(&offline.port);
    ecx_setbufstat(&offline.port, idx, EC_BUF_EMPTY);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    EXPECT_FALSE(read_done);
  }
  reader.join();
  EXPECT_TRUE(read_done);
}

TEST(PriorityInheritingMutex, RecursiveIsReleasedAfterTheLastUnlock)
{
  PriorityInheritingMutex mutex{ PriorityInheritingMutex::Recursive{} };
  const auto locked_elsewhere = [&mutex] {
    bool acquired = false;
    std::thread([&] {
      acquired = mutex.try_lock();
      if (acquired) {
        mutex.unlock();
      }
    }).join();
    return !acquired;
  };

  mutex.lock();
  mutex.lock();
  mutex.unlock();
  EXPECT_TRUE(locked_elsewhere());
  mutex.unlock();
  EXPECT_FALSE(locked_elsewhere());
}
