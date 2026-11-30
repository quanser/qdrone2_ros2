// Copyright 2026 Quanser Consulting Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// =============================================================================
// StreamServer: the Quanser Persistent Stream API (quanser_persistent_stream.h) in server mode
// =============================================================================
//
// Why a persistent stream: it owns its own send / receive threads, reconnects by itself, and
// its send / receive calls never block. The ROS timer can call them every cycle whether or not
// the model is running: before the model connects (or after it disconnects) they just return
// an error, and the next call picks up a new connection automatically.
//
// Why a server: in QD2_DroneStack_PID_2021a the stream block is a Stream CLIENT that connects
// to the -URI_Host model argument. pstream_listen makes this process the other end. A
// persistent server accepts one client at a time; when the model restarts, the new instance
// is accepted in place of the old one.
//
// Data: fixed-size arrays of doubles (16 out, 1 in), little endian, no dimension header.
// These must match the model's Stream Client block exactly, otherwise the model reads garbage.
//
// This is the only file that includes Quanser headers, so the rest of the package (and the
// unit tests) builds without the SDK headers.
// =============================================================================

#include "qdrone2_hardware/stream_interface.hpp"

#include <cstring>

// The Linux Quanser SDK on the QDrone 2 installs headers under include/quanser/; the Windows
// QUARC install puts them directly in include/.
#if __has_include("quanser/quanser_persistent_stream.h")
#include "quanser/quanser_thread.h"
#include "quanser/quanser_persistent_stream.h"
#include "quanser/quanser_errors.h"
#else
#include "quanser_thread.h"
#include "quanser_persistent_stream.h"
#include "quanser_errors.h"
#endif

namespace qdrone2_hardware
{

// The protocol is defined in doubles; t_double is what the SDK sends. They must be the same.
static_assert(sizeof(t_double) == sizeof(double), "t_double must be an 8-byte IEEE-754 double");

// Quanser types kept out of the public header (pimpl).
struct StreamServer::Impl
{
  t_pstream stream{nullptr};   // handle from pstream_listen
  bool open{false};
  // The SDK copies these into its FIFOs on each pstream_send / pstream_receive call.
  t_double send_buffer[protocol::NUM_SEND_UNITS] = {0.0};
  t_double receive_buffer[protocol::NUM_RECEIVE_UNITS] = {0.0};
};

StreamServer::StreamServer()
: impl_(new Impl())
{
}

StreamServer::~StreamServer()
{
  close();
}

// Creates the listening persistent stream. Returns at once; no client is needed yet.
// Returns 0 on success, otherwise the negative Quanser error code (e.g. port in use).
int StreamServer::listen(const std::string & uri)
{
  if (impl_->open) {
    return 0;
  }

  // Each option mirrors a parameter of the model's Stream Client block
  // (Communication/Stream Client in QD2_DroneStack_PID_2021a.slx):
  t_pstream_options options;
  std::memset(&options, 0, sizeof(options));   // every field defined, including reserved ones
  options.size = sizeof(options);

  options.flags = 0;
  options.flags |= PSTREAM_FLAG_LITTLE_ENDIAN;       // byte_order = little endian
  options.flags |= PSTREAM_FLAG_MULTITHREADED;       // implementation = blocking I/O in a separate thread
  options.flags |= PSTREAM_FLAG_MINIMIZE_LATENCY;    // optimization = Minimum latency (flush every send)
  options.flags |= PSTREAM_FLAG_SEND_MOST_RECENT;    // send_options = Send most recent data
  options.flags |= PSTREAM_FLAG_RECEIVE_MOST_RECENT; // receive_options = Receive most recent data

  // Outgoing: 16 doubles per pstream_send, sent atomically (one packet = one model sample).
  options.send_unit_size = sizeof(t_double);
  options.num_send_units = static_cast<t_int>(protocol::NUM_SEND_UNITS);
  options.send_buffer_size = 1460;     // bytes; block receive_buffer_size (>= 16 * 8 = 128)
  options.send_fifo_size = 1000;       // samples; block receive_fifo_size
  options.send_thread_attributes = NULL;   // default thread attributes

  // Incoming: 1 double per pstream_receive (the echoed timestamp).
  options.receive_unit_size = sizeof(t_double);
  options.num_receive_units = static_cast<t_int>(protocol::NUM_RECEIVE_UNITS);
  options.receive_buffer_size = 1460;  // bytes; block send_buffer_size
  options.receive_fifo_size = 1000;    // samples; block send_fifo_size
  options.receive_thread_attributes = NULL;

  // Fixed-size signals: the block has send_dimensions and receive_dimensions off, so no
  // dimension header is sent or expected.
  options.max_send_dimensions = NULL;
  options.num_send_dimensions = 0;
  options.max_receive_dimensions = NULL;
  options.num_receive_dimensions = 0;

  const t_error result = pstream_listen(uri.c_str(), &options, &impl_->stream);
  last_error_ = static_cast<int>(result);
  if (result != 0) {
    impl_->stream = nullptr;
    return last_error_;
  }
  impl_->open = true;
  return 0;
}

// Queues one 16-double packet for the connected model. Never blocks.
//   OK          queued (with "most recent", an older unsent packet is replaced)
//   WOULD_BLOCK queued but not sent yet; the link is still up
//   ERROR       no client connected or the link broke; safe to keep calling, the stream
//               reconnects on its own
IoStatus StreamServer::send(const protocol::SendPacket & packet)
{
  if (!impl_->open) {
    last_error_ = 0;
    return IoStatus::ERROR;
  }
  for (std::size_t i = 0; i < protocol::NUM_SEND_UNITS; ++i) {
    impl_->send_buffer[i] = static_cast<t_double>(packet[i]);
  }
  const t_int result = pstream_send(impl_->stream, impl_->send_buffer);
  last_error_ = static_cast<int>(result);
  if (result >= 0) {
    return IoStatus::OK;
  }
  return result == -QERR_WOULD_BLOCK ? IoStatus::WOULD_BLOCK : IoStatus::ERROR;
}

// Reads the most recent packet from the model (1 double). Never blocks.
//   OK          `packet` holds the latest value (may equal the previous read)
//   WOULD_BLOCK nothing new; `packet` untouched
//   ERROR       no client / link broke; `packet` untouched
IoStatus StreamServer::receive(protocol::ReceivePacket & packet)
{
  if (!impl_->open) {
    last_error_ = 0;
    return IoStatus::ERROR;
  }
  const t_int result = pstream_receive(impl_->stream, impl_->receive_buffer);
  last_error_ = static_cast<int>(result);
  // Any non-negative value is success. Callers detect new data by a changed echo value.
  if (result >= 0) {
    for (std::size_t i = 0; i < protocol::NUM_RECEIVE_UNITS; ++i) {
      packet[i] = static_cast<double>(impl_->receive_buffer[i]);
    }
    return IoStatus::OK;
  }
  return result == -QERR_WOULD_BLOCK ? IoStatus::WOULD_BLOCK : IoStatus::ERROR;
}

// Connection state reported by the SDK, mapped to the package enum. CONNECTED means a model
// is attached; it does not prove the model is still sending (the node checks the echo age).
LinkState StreamServer::state() const
{
  if (!impl_->open) {
    return LinkState::NOT_CONNECTED;
  }
  t_pstream_state s;
  if (pstream_get_state(impl_->stream, &s) != 0) {
    return LinkState::UNKNOWN;
  }
  switch (s) {
    case PSTREAM_STATE_NOT_CONNECTED: return LinkState::NOT_CONNECTED;
    case PSTREAM_STATE_CONNECTING: return LinkState::CONNECTING;
    case PSTREAM_STATE_CONNECTED: return LinkState::CONNECTED;
    case PSTREAM_STATE_CLOSING: return LinkState::CLOSING;
    default: return LinkState::UNKNOWN;
  }
}

// Drops the client and stops listening: pstream_shutdown ends the current connection and
// refuses new ones, pstream_close stops the threads and frees the stream. The model sees the
// disconnect as a communication issue. Safe to call more than once (destructor calls it too).
void StreamServer::close()
{
  if (!impl_ || !impl_->open) {
    return;
  }
  pstream_shutdown(impl_->stream);
  pstream_close(impl_->stream);
  impl_->stream = nullptr;
  impl_->open = false;
}

bool StreamServer::is_open() const
{
  return impl_->open;
}

// Names used in log lines and on ~/status.
const char * to_string(LinkState state)
{
  switch (state) {
    case LinkState::NOT_CONNECTED: return "NOT_CONNECTED";
    case LinkState::CONNECTING: return "CONNECTING";
    case LinkState::CONNECTED: return "CONNECTED";
    case LinkState::CLOSING: return "CLOSING";
    case LinkState::UNKNOWN: return "UNKNOWN";
  }
  return "UNKNOWN";
}

}  // namespace qdrone2_hardware
