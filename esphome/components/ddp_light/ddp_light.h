// © Copyright 2025 Stuart Parmenter
// SPDX-License-Identifier: MIT

#pragma once

#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/components/light/addressable_light.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/ddp/ddp.h"
#include "esphome/components/ddp/ddp_renderer.h"

#include <atomic>

namespace esphome {
namespace ddp {

// Standalone DDP renderer that writes directly to an AddressableLight
// without requiring an effect entry in the light's effects list.
class DdpLight : public Component, public DdpRenderer {
 public:
  // Configuration
  void set_parent(DdpComponent* parent) { parent_ = parent; }
  void set_light(light::AddressableLightState* light_state) { light_state_ = light_state; }
  void set_stream_id(uint8_t id) { stream_id_ = id; }
  void set_timeout(uint32_t timeout_ms) { timeout_ms_ = timeout_ms; }
  void set_enabled(bool enabled);
  bool is_enabled() const { return enabled_.load(std::memory_order_acquire); }

  // Component lifecycle (MAIN THREAD)
  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

  // DdpRenderer interface (on_data/on_push called in UDP TASK CONTEXT)
  void on_data(size_t offset_px, const uint8_t* pixels,
               PixelFormat format, size_t pixel_count) override;
  void on_push() override;
  uint8_t get_stream_id() const override { return stream_id_; }
  bool get_dimensions(int* w, int* h) const override;
  const char* get_name() const override;
  bool renderer_loop() override;

 protected:
  light::AddressableLight* get_addressable_() const;
  void init_strip_();
  void free_buffer_();
  void restore_light_();

  DdpComponent* parent_{nullptr};
  light::AddressableLightState* light_state_{nullptr};
  uint8_t stream_id_{0};

  // Frame buffer - RGBW format (lazily allocated in PSRAM if available)
  uint8_t* frame_buffer_{nullptr};
  size_t frame_pixels_{0};
  std::atomic<bool> frame_ready_{false};
  std::atomic<bool> enabled_{true};

  // Idle timeout & override state (MAIN THREAD ONLY)
  // 0 = disabled (hold last received frame indefinitely)
  uint32_t timeout_ms_{0};
  uint32_t last_frame_ms_{0};
  bool ddp_active_{false};
  bool was_on_{false};

  // White channel support detection
  bool supports_white_{false};

  mutable char name_buf_[ENTITY_NAME_BUF_SIZE]{};

  RAMAllocator<uint8_t> allocator_;
};

// Optional persisted switch to enable/ignore incoming DDP packets
class DdpLightEnabledSwitch : public switch_::Switch, public Component {
 public:
  void set_parent(DdpLight* parent) { parent_ = parent; }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

 protected:
  void write_state(bool state) override;
  DdpLight* parent_{nullptr};
};

}  // namespace ddp
}  // namespace esphome
