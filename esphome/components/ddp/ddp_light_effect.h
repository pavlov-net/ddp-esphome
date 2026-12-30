// © Copyright 2025 Stuart Parmenter
// SPDX-License-Identifier: MIT

#pragma once

#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/components/light/addressable_light_effect.h"
#include "ddp.h"
#include "ddp_renderer.h"

#include <vector>
#include <atomic>
#include <string>

namespace esphome {
namespace ddp {

// DDP renderer that outputs to AddressableLight as an effect (like E1.31)
class DdpLightEffect : public light::AddressableLightEffect, public DdpRenderer {
 public:
  explicit DdpLightEffect(const char* name) : AddressableLightEffect(name) {}

  // Configuration
  void set_parent(DdpComponent* parent) { parent_ = parent; }
  void set_stream_id(uint8_t id) { stream_id_ = id; }
  void set_timeout(uint32_t timeout_ms) { timeout_ms_ = timeout_ms; }
  void set_auto_start(bool auto_start) { auto_start_ = auto_start; }

  // DdpRenderer interface (UDP TASK CONTEXT except setup/loop)
  void on_data(size_t offset_px, const uint8_t* pixels,
               PixelFormat format, size_t pixel_count) override;
  void on_push() override;
  uint8_t get_stream_id() const override { return stream_id_; }
  bool get_dimensions(int* w, int* h) const override;
  const char* get_name() const override;
  void setup() override;
  bool loop() override;

  // AddressableLightEffect interface (MAIN THREAD)
  void start() override;
  void stop() override;
  void apply(light::AddressableLight& it, const Color& current_color) override;

 protected:
  void init_strip_();

  DdpComponent* parent_{nullptr};
  uint8_t stream_id_{0};
  bool auto_start_{false};

  // Frame buffer - RGBW format (owned by effect, heap-allocated)
  // Large allocation (e.g., 256x4 = 1KB typical), so allocated lazily for PSRAM if available
  uint8_t* frame_buffer_{nullptr};  // RGBW frame buffer
  size_t frame_pixels_{0};          // Expected pixel count (num_leds)
  std::atomic<bool> frame_ready_{false};  // True when frame is ready to apply()
  std::atomic<bool> active_{false};       // True while effect is currently running

  // Optional idle timeout (MAIN THREAD ONLY)
  // 0 = disabled (hold last received frame indefinitely)
  uint32_t timeout_ms_{0};
  uint32_t last_frame_ms_{0};
  bool timed_out_{false};
  bool fallback_color_applied_{false};
  Color last_fallback_color_{Color::BLACK};

  // Auto-start override state (MAIN THREAD ONLY)
  bool auto_starting_{false};
  bool auto_started_{false};
  bool pending_restore_{false};
  bool was_on_{false};
  std::string prev_effect_name_;

  // White channel support detection
  bool supports_white_{false};  // True if strip supports ColorMode::RGB_WHITE

  // Allocator for frame buffer (tries PSRAM first, falls back to internal RAM)
  RAMAllocator<uint8_t> allocator_;
};

}  // namespace ddp
}  // namespace esphome
