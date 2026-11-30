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

// Thin wrapper over the Quanser Persistent Stream API in SERVER mode (pstream_listen).
// QD2_DroneStack_PID_2021a is the Stream Client and connects to the URI given by its
// -URI_Host model argument, so this node listens. Quanser headers stay in the .cpp.

#ifndef QDRONE2_HARDWARE__STREAM_INTERFACE_HPP_
#define QDRONE2_HARDWARE__STREAM_INTERFACE_HPP_

#include <memory>
#include <string>

#include "qdrone2_hardware/stream_protocol.hpp"

namespace qdrone2_hardware
{

enum class IoStatus
{
  OK,           // pstream_* returned >= 0
  WOULD_BLOCK,  // -QERR_WOULD_BLOCK: nothing new / queued; link still up
  ERROR,        // other negative code; the persistent stream retries by itself
};

enum class LinkState
{
  NOT_CONNECTED,
  CONNECTING,
  CONNECTED,
  CLOSING,
  UNKNOWN,
};

class StreamServer
{
public:
  StreamServer();
  ~StreamServer();

  StreamServer(const StreamServer &) = delete;
  StreamServer & operator=(const StreamServer &) = delete;

  // pstream_listen. Returns 0 on success, else the negative Quanser error code.
  // Returns immediately; a client is accepted during later send/receive calls.
  int listen(const std::string & uri);

  IoStatus send(const protocol::SendPacket & packet);
  IoStatus receive(protocol::ReceivePacket & packet);
  LinkState state() const;

  // pstream_shutdown + pstream_close. Safe to call more than once.
  void close();

  bool is_open() const;
  int last_error() const {return last_error_;}

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  int last_error_{0};
};

const char * to_string(LinkState state);

}  // namespace qdrone2_hardware

#endif  // QDRONE2_HARDWARE__STREAM_INTERFACE_HPP_
