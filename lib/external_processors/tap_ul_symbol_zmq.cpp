// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "tap_ul_symbol_zmq.h"
#include "ocudu/phy/support/resource_grid_reader.h"
#include "ocudu/phy/support/resource_grid_writer.h"

using namespace ocudu;

void tap_ul_symbol_zmq::capture_and_send(const resource_grid_reader& grid_reader, slot_point slot)
{
  // Increment the sampling counter.
  sampling_counter++;

  // Check if we should capture this occurrence (mimics OAI's sampling_counter > sampling_threshold check).
  if (sampling_counter <= sampling_threshold) {
    return;
  }

  // Reset the sampling counter (mirrors OAI: e3_sm_spectrum_control->sampling_counter = 0).
  sampling_counter = 0;

  // Check if the target slot matches (if target_slot >= 0, filter by slot; if -1, capture all slots).
  if (target_slot >= 0 && static_cast<unsigned>(target_slot) != slot.slot_index()) {
    return;
  }

  // Validate that the target symbol is within the grid dimensions.
  unsigned nof_symbols = grid_reader.get_nof_symbols();
  if (target_symbol >= nof_symbols) {
    logger.warning("Target symbol {} exceeds grid dimensions ({} symbols). Skipping capture.",
                   target_symbol,
                   nof_symbols);
    return;
  }

  unsigned nof_ports  = grid_reader.get_nof_ports();
  unsigned nof_subc   = grid_reader.get_nof_subc();

  logger.debug("Capturing UL symbol: slot={}, symbol={}, ports={}, subc={}",
               slot.slot_index(),
               target_symbol,
               nof_ports,
               nof_subc);

  // Calculate total I/Q samples: ports * subcarriers. Each I/Q pair = 2 floats.
  unsigned total_samples = nof_ports * nof_subc;

  // Allocate a buffer for the metadata (3 uint32_t) + raw I/Q data (total_samples * 2 floats).
  // Format: [frame (uint32), slot (uint32), symbol (uint32), I0, Q0, I1, Q1, ...]
  std::vector<float> send_buffer(3 + total_samples * 2);

  // Pack metadata as floats (uint32 stored in float representation, decoded on Python side).
  uint32_t frame_u32  = static_cast<uint32_t>(slot.sfn());
  uint32_t slot_u32   = static_cast<uint32_t>(slot.slot_index());
  uint32_t symbol_u32 = static_cast<uint32_t>(target_symbol);
  std::memcpy(&send_buffer[0], &frame_u32,  sizeof(uint32_t));
  std::memcpy(&send_buffer[1], &slot_u32,   sizeof(uint32_t));
  std::memcpy(&send_buffer[2], &symbol_u32, sizeof(uint32_t));

  // Temporary buffer for reading one symbol's worth of cbf16_t data from the grid.
  std::vector<cf_t> temp_symbol(nof_subc);

  // Fill the I/Q samples for all ports and subcarriers of the target symbol.
  size_t sample_idx = 3; // Start after metadata.
  for (unsigned i_port = 0; i_port < nof_ports; ++i_port) {
    // get() copies and converts from internal cbf16_t to cf_t.
    grid_reader.get(temp_symbol, i_port, target_symbol, 0);

    for (unsigned i_subc = 0; i_subc < nof_subc; ++i_subc) {
      send_buffer[sample_idx++] = temp_symbol[i_subc].real();
      send_buffer[sample_idx++] = temp_symbol[i_subc].imag();
    }
  }

  // Send the buffer asynchronously via ZMQ.
  bool success = deps->get_executor().defer(
      [this, buff = std::move(send_buffer)]() { deps->get_backend().send_buffer(buff); });
  if (!success) {
    logger.warning("Failed to defer send buffer task for UL symbol tap.");
  }
}

void tap_ul_symbol_zmq::process(resource_grid_writer&                                     grid_writer,
                                const resource_grid_reader&                               grid_reader,
                                slot_point                                                slot,
                                unsigned                                                  symbol,
                                span<const uplink_pdu_slot_repository::pusch_pdu>         pusch_pdus,
                                span<const uplink_pdu_slot_repository::pucch_pdu>         pucch_pdus,
                                span<const pucch_processor::format1_common_configuration> pucch_f1_pdus,
                                span<const uplink_pdu_slot_repository::srs_pdu>           srs_pdus)
{
  // Invoke base instance processing if present.
  if (base_instance) {
    base_instance->process(grid_writer, grid_reader, slot, symbol, pusch_pdus, pucch_pdus, pucch_f1_pdus, srs_pdus);
  }

  // Capture only when we hit the target symbol (mirrors OAI's symbol extraction on 12th symbol).
  if (symbol == target_symbol) {
    capture_and_send(grid_reader, slot);
  }
}

void tap_ul_symbol_zmq::process_quiet(const resource_grid_reader& grid_reader, slot_point slot)
{
  // Invoke base instance processing if present.
  if (base_instance) {
    base_instance->process_quiet(grid_reader, slot);
  }

  // For quiet slot processing, we also check if the target symbol is within the grid.
  unsigned nof_symbols = grid_reader.get_nof_symbols();
  if (target_symbol < nof_symbols) {
    capture_and_send(grid_reader, slot);
  }
}

void tap_ul_symbol_zmq::process_prach(prach_buffer& buffer, const prach_buffer_context& context)
{
  // Invoke base instance processing if present.
  if (base_instance) {
    base_instance->process_prach(buffer, context);
  }
}
