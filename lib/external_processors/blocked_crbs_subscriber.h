// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#pragma once

#include "ocudu/ocudulog/ocudulog.h"
#include <atomic>
#include <memory>
#include <string>
#include <thread>

namespace ocudu {

/// \brief Receives blocked-CRB indication messages from the dApp over ZeroMQ and updates the shared
/// \c blocked_crbs_provider.
///
/// The dApp (e.g. \c zmq_ul_symbol_server.py) PUSHes a plain-text, comma-separated indication line whenever it
/// detects an incumbent in the spectrum. Message format (no binary encoding):
/// \code
/// frame,slot[,prb0,prb1,...]
/// \endcode
/// An empty PRB list clears the previously blocked CRBs.
///
/// This class binds a ZMQ PULL socket on a dedicated thread and writes the parsed PRB list into
/// \ref get_blocked_crbs_provider(), which the scheduler reads at each slot boundary. It runs fully independently of
/// the scheduler thread and therefore never disrupts the scheduling path.
class blocked_crbs_subscriber
{
public:
  /// \brief Starts the receiver thread and binds the given address.
  ///
  /// \param bind_address_ ZMQ PULL bind address (e.g. "tcp://*:5560") that the dApp connects to.
  explicit blocked_crbs_subscriber(std::string bind_address_);

  /// Stops the receiver thread and releases the ZMQ resources.
  ~blocked_crbs_subscriber();

  /// Returns the ZMQ bind address this subscriber is bound to.
  const std::string& get_bind_address() const { return bind_address; }

  blocked_crbs_subscriber(const blocked_crbs_subscriber&) = delete;
  blocked_crbs_subscriber& operator=(const blocked_crbs_subscriber&) = delete;

private:
  /// Receive loop.
  void run();
  /// Parses a single indication message and updates the shared provider.
  void handle_message(const void* data, size_t size);

  /// Logger object.
  ocudulog::basic_logger& logger;
  /// ZMQ bind address.
  std::string bind_address;
  /// Stop flag for the receiver thread.
  std::atomic<bool> stop{false};
  /// Receiver thread.
  std::thread thread;
};

/// \brief Returns the process-wide blocked-CRB subscriber, creating it on first use.
///
/// The subscriber runs on its own thread for the whole process lifetime. It is deliberately decoupled from the
/// lifetime of the PHY tap factory that requested its creation: the factory chain is destroyed once the upper PHY is
/// assembled (e.g. when \c create_du_low returns), which would otherwise tear down the ZMQ socket right after binding.
/// Mirrors the role of OAI's global \c e3_sm_spectrum_control.
///
/// \param bind_address ZMQ PULL bind address (e.g. "tcp://*:5560"). Only used on the first call; subsequent calls with
///                     a different address are ignored (a warning is logged).
/// \return Reference to the process-wide subscriber.
inline blocked_crbs_subscriber& start_blocked_crbs_subscriber(const std::string& bind_address)
{
  static std::unique_ptr<blocked_crbs_subscriber> subscriber;
  if (!subscriber) {
    subscriber = std::make_unique<blocked_crbs_subscriber>(bind_address);
  } else if (subscriber->get_bind_address() != bind_address) {
    ocudulog::basic_logger& logger = ocudulog::fetch_basic_logger("PHY_TAP", true);
    logger.warning("Blocked-CRB subscriber already running on {}; ignoring requested bind address {}",
                   subscriber->get_bind_address(),
                   bind_address);
  }
  return *subscriber;
}

} // namespace ocudu
