// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "blocked_crbs_subscriber.h"
#include "external_ul_processor_example_impl.h"
#include "external_ul_processor_factory.h"
#include "tap_ul_resource_grid_epre_zmq.h"
#include "tap_ul_symbol_zmq.h"
#include "zmq_server_backend.h"
#include "ocudu/support/executors/task_worker.h"

using namespace ocudu;

namespace {

/// Factory that creates an example external uplink processor.
class external_ul_processor_example_factory : public external_ul_processor_factory
{
public:
  /// Factory constructor.
  external_ul_processor_example_factory(unsigned                               nof_rb_,
                                        unsigned                               nof_ports_,
                                        std::optional<tdd_ul_dl_config_common> tdd_pattern_,
                                        const std::string&                     processor_arguments_) :
    nof_rb(nof_rb_), nof_ports(nof_ports_), tdd_pattern(tdd_pattern_), processor_arguments(processor_arguments_)
  {
  }

  // See interface for documentation.
  std::unique_ptr<external_ul_processor> create() override
  {
    // Create and return the dummy external UL processor.
    return std::make_unique<external_ul_processor_example_impl>(nof_rb, nof_ports, tdd_pattern, processor_arguments);
  }

private:
  /// Number of resource blocks to process in the resource grid.
  unsigned nof_rb;
  /// Number of ports to process.
  unsigned nof_ports;
  /// TDD configuration.
  std::optional<tdd_ul_dl_config_common> tdd_pattern;
  /// External processor arguments.
  std::string processor_arguments;
};

/// \brief Factory for creating uplink resource grid energy per subcarrier tap processors.
///
/// This factory class implements the \ref external_ul_processor_factory interface to create tap processors that monitor
/// and analyze uplink resource grid data. The created processors calculate energy per subcarrier measurements and
/// transmit them to a ZeroMQ backend.
class tap_ul_resource_grid_epre_zmq_factory : public external_ul_processor_factory
{
public:
  /// \brief Constructs the tap processor factory with base factory and ZeroMQ backend address.
  ///
  /// \param base_factory_        Optional base processor factory for chaining operations.
  /// \param backend_zmq_address_ The ZeroMQ address to bind.
  tap_ul_resource_grid_epre_zmq_factory(std::shared_ptr<external_ul_processor_factory> base_factory_,
                                        const std::string&                             backend_zmq_address_) :
    base_factory(std::move(base_factory_)), backend_zmq_address(backend_zmq_address_)
  {
    ocudu_assert(!backend_zmq_address.empty(), "The ZMQ address must cannot be empty.");
  }

  // See the external_ul_processor_factory interface for documentation.
  std::unique_ptr<external_ul_processor> create() override
  {
    // Create shared dependencies if they have not been created yet.
    if (!shared_deps) {
      shared_deps = std::make_shared<tap_ul_resource_grid_epre_zmq::dependencies>(backend_zmq_address);
    }

    // Create base instance if the base factory is present.
    std::unique_ptr<external_ul_processor> base_instance;
    if (base_factory) {
      base_instance = base_factory->create();
    }

    // Create actual processor wrapper.
    return std::make_unique<tap_ul_resource_grid_epre_zmq>(std::move(base_instance), shared_deps);
  }

private:
  /// Shared dependencies for all the taps.
  std::shared_ptr<tap_ul_resource_grid_epre_zmq::dependencies> shared_deps;
  /// Base external UL processor factory.
  std::shared_ptr<external_ul_processor_factory> base_factory;
  /// ZMQ backend address to bind.
  std::string backend_zmq_address;
};

// [EXTERNAL CODE INSERTION START] Define your own external UL processor factories here.

/// \brief Factory for creating UL symbol ZMQ tap processors.
///
/// This factory wraps the base processor with the tap_ul_symbol_zmq processor, which captures
/// raw I/Q samples from a specific symbol in the resource grid and sends them via ZMQ.
/// This mirrors the behaviour of OAI's T_GNB_PHY_UL_FREQ_SENSING_SYMBOL T_tracer.
class tap_ul_symbol_zmq_factory : public external_ul_processor_factory
{
public:
  /// \brief Constructs the UL symbol tap processor factory.
  tap_ul_symbol_zmq_factory(std::shared_ptr<external_ul_processor_factory> base_factory_,
                            const std::string&                             backend_zmq_address_,
                            unsigned                                       target_symbol_,
                            int                                            target_slot_,
                            unsigned                                       sampling_threshold_) :
    base_factory(std::move(base_factory_)),
    backend_zmq_address(backend_zmq_address_),
    target_symbol(target_symbol_),
    target_slot(target_slot_),
    sampling_threshold(sampling_threshold_)
  {
    ocudu_assert(!backend_zmq_address.empty(), "The ZMQ address must cannot be empty.");
  }

  // See the external_ul_processor_factory interface for documentation.
  std::unique_ptr<external_ul_processor> create() override
  {
    // Create shared dependencies if they have not been created yet.
    if (!shared_deps) {
      shared_deps = std::make_shared<tap_ul_symbol_zmq::dependencies>(backend_zmq_address);
    }

    // Create base instance if the base factory is present.
    std::unique_ptr<external_ul_processor> base_instance;
    if (base_factory) {
      base_instance = base_factory->create();
    }

    // Create actual processor wrapper.
    return std::make_unique<tap_ul_symbol_zmq>(
        std::move(base_instance), shared_deps, target_symbol, target_slot, sampling_threshold);
  }

private:
  /// Shared dependencies for all the taps.
  std::shared_ptr<tap_ul_symbol_zmq::dependencies> shared_deps;
  /// Base external UL processor factory.
  std::shared_ptr<external_ul_processor_factory> base_factory;
  /// ZMQ backend address to bind.
  std::string backend_zmq_address;
  /// Target symbol index.
  unsigned target_symbol;
  /// Target slot index (-1 for all slots).
  int target_slot;
  /// Sampling threshold.
  unsigned sampling_threshold;
};

// [EXTERNAL CODE INSERTION END]

} // namespace

// See interface for documentation.
std::shared_ptr<external_ul_processor_factory>
ocudu::create_external_ul_procesor_example_factory(unsigned                               nof_rb,
                                                   unsigned                               nof_ports,
                                                   std::optional<tdd_ul_dl_config_common> tdd_pattern,
                                                   const std::string&                     processor_arguments)
{
  // Try parsing the blocked-CRB indication subscriber bind address. When set, a dedicated process-wide thread
  // subscribes to the dApp's indication messages and updates the scheduler's blocked CRBs. The subscriber is a
  // singleton decoupled from this factory's lifetime (see start_blocked_crbs_subscriber).
  std::smatch match;
  std::regex  blocked_crbs_regex(R"(blocked_crbs_indication=([^,;]*))");
  if (std::regex_search(processor_arguments, match, blocked_crbs_regex)) {
    start_blocked_crbs_subscriber(match[1].str());
  }

  // Create base plugin factory.
  std::shared_ptr<external_ul_processor_factory> factory =
      std::make_shared<external_ul_processor_example_factory>(nof_rb, nof_ports, tdd_pattern, processor_arguments);

  // Try parsing the UL tap ZMQ binding address.
  std::regex backend_zmq_address_regex(R"(tap_ul_epre=([^,;]*))");
  if (std::regex_search(processor_arguments, match, backend_zmq_address_regex)) {
    factory = std::make_shared<tap_ul_resource_grid_epre_zmq_factory>(std::move(factory), match[1].str());
  }

  // Try parsing the UL symbol tap ZMQ binding address (mirrors OAI T_GNB_PHY_UL_FREQ_SENSING_SYMBOL behaviour).
  unsigned    target_symbol      = 12;
  int         target_slot        = 8;
  unsigned    sampling_threshold = 1;
  std::string symbol_tap_address =
      parse_ul_symbol_tap_args(processor_arguments, target_symbol, target_slot, sampling_threshold);
  if (!symbol_tap_address.empty()) {
    // Create a factory that wraps the base factory with the UL symbol ZMQ tap.
    factory = std::make_shared<tap_ul_symbol_zmq_factory>(
        std::move(factory), symbol_tap_address, target_symbol, target_slot, sampling_threshold);
  }

  // Create and return the external UL processor dummy factory.
  return factory;
}

// [EXTERNAL CODE INSERTION START] Define your own external UL processor factory creation functions here.

// [EXTERNAL CODE INSERTION END]
