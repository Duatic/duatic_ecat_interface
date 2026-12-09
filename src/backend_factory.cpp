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

#include <memory>

#include "duatic_ecat_interface/exceptions.hpp"
#include "duatic_ecat_interface/internal/backend_impl.hpp"
#include "duatic_ecat_interface/internal/soem/soem_backend.hpp"
#ifdef DUATIC_ECAT_WITH_ETHERLAB
#include "duatic_ecat_interface/internal/etherlab/etherlab_backend.hpp"
#endif

namespace duatic::ecat_interface::internal
{
std::unique_ptr<EthercatBus::BackendImpl> make_backend(const EthercatBus::Parameters& params, EthercatBus* owner)
{
  switch (params.backend) {
    case Backend::SOEM:
      return soem::make_soem_backend(params, owner);
    case Backend::Etherlab:
#ifdef DUATIC_ECAT_WITH_ETHERLAB
      return etherlab::make_etherlab_backend(params, owner);
#else
      break;
#endif
    case Backend::Unknown:
      break;
  }
  throw BackendError("Backend '" + to_string(params.backend) +
                         "' is not available in this build of duatic_ecat_interface",
                     params.backend);
}
}  // namespace duatic::ecat_interface::internal
