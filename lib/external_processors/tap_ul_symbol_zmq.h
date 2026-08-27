// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#pragma once

#include "external_ul_processor.h"
#include "zmq_server_backend.h"
#include "ocudu/adt/detail/concurrent_queue_params.h"
#include "ocudu/ocudulog/ocudulog.h"
#include "ocudu/support/executors/task_executor.h"
#include "ocudu/support/executors/task_worker.h"
#include "ocudu/support/memory_pool/bounded_object_pool.h"
#include <regex>
#include <vector>

namespace ocudu {

/// \brief ZeroMQ-based PHY tap that sends raw UL resource grid symbol data.
///
/// This class implements an external uplink processor that captures specific UL symbols
/// from the resource grid and transmits the raw I/Q samples to a ZeroMQ backend.
/// This mirrors the behaviour of the OAI T_tracer (T_GNB_PHY_UL_FREQ_SENSING_SYMBOL)
/// but uses ZMQ instead of T_tracer for data transport.
class tap_ul_symbol_zmq : public external_ul_processor
{
public:
  /// \brief Collects the necessary dependencies for the UL symbol tap processor.
  class dependencies
  {
  public:
    /// \brief Constructs the dependencies with the specified backend address.
    ///
    /// \param backend_address The ZeroMQ address to bind.
    dependencies(std::string backend_address) :
      worker("ULPhyTap", default_queue_size), executor(worker), backend(backend_address)
    {
    }

    /// Destructor that stops the internal task worker thread.
    ~dependencies() { worker.stop(); }

    /// Retrieves the task executor for asynchronous operations.
    task_executor& get_executor() { return executor; }

    /// Retrieves the ZeroMQ backend for sending measurements.
    zmq_server_backend& get_backend() { return backend; }

  private:
    /// Default queue size for the task worker.
    static constexpr unsigned default_queue_size = 2048;
    /// Default queue policy for concurrent operations.
    static constexpr concurrent_queue_policy default_queue_policy = concurrent_queue_policy::locking_mpsc;

    /// Internal task worker thread.
    general_task_worker<default_queue_policy> worker;
    /// Executor implementation.
    general_task_worker_executor<default_queue_policy> executor;
    /// Uplink tap backend.
    zmq_server_backend backend;
  };

  /// \brief Constructor that initializes the UL symbol tap processor.
  ///
  /// \param base_instance_        Optional base processor instance for chaining operations.
  /// \param deps_                 Shared dependencies required for processor operation.
  /// \param target_symbol_        The specific symbol index within the slot to capture (default: 12, matching OAI).
  /// \param target_slot_          The specific slot index to capture (-1 means all slots, default: 8 matching OAI).
  /// \param sampling_threshold_   Number of slots to skip between captures (default: 1, every occurrence).
  tap_ul_symbol_zmq(std::unique_ptr<external_ul_processor> base_instance_,
                    std::shared_ptr<dependencies>          deps_,
                    unsigned                               target_symbol_       = 12,
                    int                                    target_slot_         = 8,
                    unsigned                               sampling_threshold_  = 1) :
    logger(ocudulog::fetch_basic_logger("PHY_TAP", true)),
    base_instance(std::move(base_instance_)),
    deps(std::move(deps_)),
    sampling_threshold(sampling_threshold_),
    target_symbol(target_symbol_),
    target_slot(target_slot_)
  {
  }

  // See the interface for documentation.
  void process(resource_grid_writer&                                     grid_writer,
               const resource_grid_reader&                               grid_reader,
               slot_point                                                slot,
               unsigned                                                  symbol,
               span<const uplink_pdu_slot_repository::pusch_pdu>         pusch_pdus,
               span<const uplink_pdu_slot_repository::pucch_pdu>         pucch_pdus,
               span<const pucch_processor::format1_common_configuration> pucch_f1_pdus,
               span<const uplink_pdu_slot_repository::srs_pdu>           srs_pdus) override;

  // See the interface for documentation.
  void process_quiet(const resource_grid_reader& grid_reader, slot_point slot) override;

  // See the interface for documentation.
  void process_prach(prach_buffer& buffer, const prach_buffer_context& context) override;

private:
  /// Captures and sends the resource grid data for the target symbol via ZMQ.
  void capture_and_send(const resource_grid_reader& grid_reader, slot_point slot);

  /// Logger object.
  ocudulog::basic_logger& logger;
  /// Optional instance for chaining.
  std::unique_ptr<external_ul_processor> base_instance;
  /// Shared dependencies.
  std::shared_ptr<dependencies> deps;
  /// Sampling counter for decimating captures (mirrors OAI's sampling_counter).
  unsigned sampling_counter = 0;
  /// Sampling threshold: capture once every N occurrences.
  unsigned sampling_threshold;
  /// Target symbol index to capture (default: 12, matching OAI's 12th symbol extraction).
  unsigned target_symbol;
  /// Target slot index to capture (-1 means all UL slots, default: 8 matching OAI).
  int target_slot;
};

/// \brief Parses the processor arguments and extracts configuration for the UL symbol tap.
///
/// Expected format: "tap_ul_symbol=[zmq_address];target_symbol=N;target_slot=N;sampling_threshold=N"
///
/// \param processor_arguments The processor arguments string.
/// \param target_symbol       Output: target symbol index.
/// \param target_slot         Output: target slot index (-1 for all slots).
/// \param sampling_threshold  Output: sampling threshold.
/// \return The ZMQ backend address if configured, empty string otherwise.
inline std::string parse_ul_symbol_tap_args(const std::string& processor_arguments,
                                             unsigned&          target_symbol,
                                             int&               target_slot,
                                             unsigned&          sampling_threshold)
{
  std::smatch match;

  // Parse the ZMQ backend address.
  std::regex tap_regex(R"(tap_ul_symbol=([^;,]*))");
  if (!std::regex_search(processor_arguments, match, tap_regex)) {
    return {};
  }

  std::string zmq_address = match[1].str();

  // Parse target symbol.
  std::regex symbol_regex(R"(target_symbol=(\d+))");
  if (std::regex_search(processor_arguments, match, symbol_regex)) {
    target_symbol = static_cast<unsigned>(std::stoul(match[1].str()));
  }

  // Parse target slot.
  std::regex slot_regex(R"(target_slot=(\-?\d+))");
  if (std::regex_search(processor_arguments, match, slot_regex)) {
    target_slot = std::stoi(match[1].str());
  }

  // Parse sampling threshold.
  std::regex threshold_regex(R"(sampling_threshold=(\d+))");
  if (std::regex_search(processor_arguments, match, threshold_regex)) {
    sampling_threshold = static_cast<unsigned>(std::stoul(match[1].str()));
  }

  return zmq_address;
}

} // namespace ocudu
