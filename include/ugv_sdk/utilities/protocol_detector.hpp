/*
 * protocol_detector.hpp
 *
 * Created on: Jul 15, 2021 14:03
 * Description:
 *
 * Copyright (c) 2021 Weston Robot Pte. Ltd.
 */

#ifndef PROTOCOL_DETECTOR_HPP
#define PROTOCOL_DETECTOR_HPP

#include <atomic>

#include "ugv_sdk/details/async_port/async_can.hpp"
#include "ugv_sdk/details/parser_base.hpp"

namespace westonrobot {
class ProtocolDetector {
 public:
  ProtocolDetector() = default;
  // Closes the port: its receive callback points at this object, and AsyncCAN keeps itself alive (and
  // its io thread reading) through the pending read, so without this a destroyed detector kept being
  // written to on every 0x151/0x221/0x241 frame.
  ~ProtocolDetector();
  ProtocolDetector(const ProtocolDetector &) = delete;
  ProtocolDetector &operator=(const ProtocolDetector &) = delete;

  bool Connect(std::string can_name);

  ProtocolVersion DetectProtocolVersion(uint32_t timeout_sec);

 private:
  std::shared_ptr<AsyncCAN> can_;
  void ParseCANFrame(can_frame *rx_frame);

  std::atomic<bool> msg_v1_detected_;
  std::atomic<bool> msg_v2_detected_;
};
}  // namespace westonrobot

#endif /* PROTOCOL_DETECTOR_HPP */
