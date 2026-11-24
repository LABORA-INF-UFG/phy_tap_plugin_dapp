// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "blocked_crbs_subscriber.h"
#include "ocudu/support/blocked_crbs_provider.h"
#include "ocudu/support/error_handling.h"
#include "fmt/format.h"
#include "fmt/ranges.h"
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <string_view>
#include <vector>
#include <zmq.h>

using namespace ocudu;

namespace {

/// Maximum supported PRB index (NR maximum BWP size). Indices above this are rejected.
constexpr uint32_t MAX_NR_PRB = 275;

/// Parses a non-empty decimal field into \c out. Returns false on any malformed input.
bool parse_u32(const std::string_view field, uint32_t& out)
{
  if (field.empty()) {
    return false;
  }
  auto res = std::from_chars(field.data(), field.data() + field.size(), out);
  return res.ec == std::errc() && res.ptr == field.data() + field.size();
}

} // namespace

blocked_crbs_subscriber::blocked_crbs_subscriber(std::string bind_address_) :
  logger(ocudulog::fetch_basic_logger("PHY_TAP", true)), bind_address(std::move(bind_address_))
{
  thread = std::thread(&blocked_crbs_subscriber::run, this);
}

blocked_crbs_subscriber::~blocked_crbs_subscriber()
{
  stop.store(true);
  if (thread.joinable()) {
    thread.join();
  }
}

void blocked_crbs_subscriber::run()
{
  void* context = ::zmq_ctx_new();
  report_fatal_error_if_not(context != nullptr, "Failed to create ZMQ context: {}", ::zmq_strerror(::zmq_errno()));

  void* socket = ::zmq_socket(context, ZMQ_PULL);
  report_fatal_error_if_not(socket != nullptr, "Failed to create ZMQ socket: {}", ::zmq_strerror(::zmq_errno()));

  // Poll the stop flag at least every 100 ms.
  int rcv_timeout = 100;
  report_fatal_error_if_not(::zmq_setsockopt(socket, ZMQ_RCVTIMEO, &rcv_timeout, sizeof(rcv_timeout)) == 0,
                            "Failed to configure socket: {}",
                            ::zmq_strerror(::zmq_errno()));

  report_fatal_error_if_not(::zmq_bind(socket, bind_address.c_str()) == 0,
                            "Failed to bind blocked-CRB indication socket {}: {}",
                            bind_address,
                            ::zmq_strerror(::zmq_errno()));

  logger.info("Blocked-CRB indication subscriber bound to {}", bind_address);

  std::vector<char> buffer(4096);
  while (not stop.load()) {
    int nbytes = ::zmq_recv(socket, buffer.data(), buffer.size(), 0);
    if (nbytes < 0) {
      if (::zmq_errno() == EAGAIN) {
        // Receive timeout; poll the stop flag again.
        continue;
      }
      logger.error("Blocked-CRB indication receive failed: {}", ::zmq_strerror(::zmq_errno()));
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    if (nbytes == 0) {
      continue;
    }
    handle_message(buffer.data(), static_cast<size_t>(nbytes));
  }

  ::zmq_close(socket);
  ::zmq_ctx_destroy(context);
}

void blocked_crbs_subscriber::handle_message(const void* data, size_t size)
{
  // Plain-text comma-separated line: "frame,slot[,prb0,prb1,...]". An empty PRB list clears the
  // previously blocked CRBs.
  std::string_view line(static_cast<const char*>(data), size);

  // Trim trailing whitespace/newlines.
  while (not line.empty() and (line.back() == '\n' or line.back() == '\r' or line.back() == ' ')) {
    line.remove_suffix(1);
  }
  if (line.empty()) {
    logger.warning("Blocked-CRB indication empty");
    return;
  }

  std::vector<uint32_t> fields;
  size_t                pos = 0;
  while (pos < line.size()) {
    const size_t           comma = line.find(',', pos);
    const std::string_view field = comma == std::string_view::npos ? line.substr(pos) : line.substr(pos, comma - pos);
    if (field.empty()) {
      // An empty field is only allowed as a trailing comma (nothing after it).
      if (comma == std::string_view::npos or comma + 1 >= line.size()) {
        break;
      }
      logger.warning("Blocked-CRB indication malformed field at position {}", pos);
      return;
    }
    uint32_t value;
    if (not parse_u32(field, value)) {
      logger.warning("Blocked-CRB indication malformed field '{}'", field);
      return;
    }
    fields.push_back(value);
    if (comma == std::string_view::npos) {
      break;
    }
    pos = comma + 1;
  }

  if (fields.size() < 2) {
    logger.warning("Blocked-CRB indication too short ({} fields)", fields.size());
    return;
  }

  const uint32_t        frame             = fields[0];
  const uint32_t        slot              = fields[1];
  const size_t          nof_received_prbs = fields.size() - 2;
  std::vector<uint16_t> prbs;
  prbs.reserve(nof_received_prbs);
  for (size_t i = 2; i < fields.size(); ++i) {
    if (fields[i] > MAX_NR_PRB) {
      logger.warning("Blocked-CRB indication PRB {} out of range, ignoring", fields[i]);
      continue;
    }
    prbs.push_back(static_cast<uint16_t>(fields[i]));
  }
  if (prbs.size() != nof_received_prbs) {
    logger.warning("Blocked-CRB indication: {} of {} PRB(s) ignored as out of range",
                   nof_received_prbs - prbs.size(),
                   nof_received_prbs);
  }

  get_blocked_crbs_provider().set_blocked_crbs(frame, slot, prbs);
  logger.info("Blocked-CRB indication from dApp (frame={}, slot={}, nof_prbs={}): {}",
              frame,
              slot,
              prbs.size(),
              fmt::format("{}", fmt::join(prbs, ",")));
}
