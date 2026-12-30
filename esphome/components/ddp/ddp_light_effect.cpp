// © Copyright 2025 Stuart Parmenter
// SPDX-License-Identifier: MIT
//
// Light effect renderer - renders DDP to AddressableLight strips

#include "ddp_light_effect.h"
#include "esphome/components/ddp/ddp_pixel_convert.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include <cstring>
#include <cinttypes>
#include <algorithm>
#include <type_traits>

namespace esphome {
namespace ddp {

static const char* TAG = "ddp.light_effect";

// Helper to extract const char* from either std::string or const char*
template<typename T>
static inline const char* get_cstr(const T& val) {
  if constexpr (std::is_pointer_v<T>) {
    return val;  // Already const char*
  } else {
    return val.c_str();  // std::string, call .c_str()
  }
}

// -------- DdpRenderer interface (UDP TASK CONTEXT) --------

void DdpLightEffect::on_data(size_t offset_px, const uint8_t* pixels,
                              PixelFormat format, size_t pixel_count) {
  // UDP TASK CONTEXT - no ESPHome APIs allowed!

  // Ignore incoming packets when effect isn't active and auto_start is disabled
  if (!active_.load(std::memory_order_acquire) && !auto_start_) {
    return;
  }

  // Allocate buffer if not yet initialized
  if (!frame_buffer_ && frame_pixels_ > 0) {
    frame_buffer_ = allocator_.allocate(frame_pixels_ * 4);  // RGBW
    if (!frame_buffer_) {
      ESP_LOGE(TAG, "Failed to allocate frame buffer (%zu bytes)", frame_pixels_ * 4);
      return;
    }
    std::memset(frame_buffer_, 0, frame_pixels_ * 4);
  }

  if (!frame_buffer_ || frame_pixels_ == 0) return;

  // Bounds check
  if (offset_px + pixel_count > frame_pixels_) {
    return;  // Silently drop out-of-bounds data
  }

  uint8_t* dst_rgbw = frame_buffer_ + (offset_px * 4);

  // Determine RGBW conversion mode based on strip capability
  RGBWMode mode = supports_white_ ? RGBWMode::ACCURATE : RGBWMode::NONE;

  // Convert all formats to RGBW on arrival (single conversion)
  if (format == PixelFormat::RGBW) {
    // Direct copy - already RGBW
    std::memcpy(dst_rgbw, pixels, pixel_count * 4);

  } else if (format == PixelFormat::RGB888) {
    // RGB888 → RGBW (mode-based: ACCURATE for RGBW strips, NONE for RGB strips)
    convert_rgb888_to_rgbw(dst_rgbw, pixels, pixel_count, mode);

  } else if (format == PixelFormat::RGB565_BE || format == PixelFormat::RGB565_LE) {
    // RGB565 → RGBW (mode-based: ACCURATE for RGBW strips, NONE for RGB strips)
    const bool src_big_endian = (format == PixelFormat::RGB565_BE);
    convert_rgb565_to_rgbw(dst_rgbw, pixels, pixel_count, src_big_endian, mode);
  }
}

void DdpLightEffect::on_push() {
  // UDP TASK CONTEXT - just set atomic flag
  if (!active_.load(std::memory_order_acquire) && !auto_start_) {
    return;
  }
  frame_ready_.store(true, std::memory_order_release);
}

bool DdpLightEffect::get_dimensions(int* w, int* h) const {
  // LED strips are 1D: report as num_leds × 1
  auto* it = get_addressable_();
  if (it) {
    if (w) *w = it->size();
    if (h) *h = 1;
    return true;
  }

  return false;
}

const char* DdpLightEffect::get_name() const {
  // Access base class name_ member directly (protected)
  // Old ESPHome: name_ is std::string, call .c_str()
  // New ESPHome (PR #11487): name_ is const char*, return directly
  return get_cstr(name_);
}

void DdpLightEffect::init_strip_() {
  int num_leds = 0;
  if (get_dimensions(&num_leds, nullptr)) {
    frame_pixels_ = (size_t)num_leds;
  }

  auto *it = get_addressable_();
  if (it) {
    auto traits = it->get_traits();
    supports_white_ = traits.supports_color_mode(light::ColorMode::RGB_WHITE);
  }
}

void DdpLightEffect::setup() {
  init_strip_();
}

bool DdpLightEffect::loop() {
  // MAIN THREAD CONTEXT (called from DdpComponent::loop())

  // Restore previous light state outside LightState::loop() to avoid re-entrancy
  if (pending_restore_) {
    pending_restore_ = false;
    if (this->state_ != nullptr) {
      const char* restore_effect = prev_effect_name_.empty() ? "None" : prev_effect_name_.c_str();
      ESP_LOGD(TAG, "DDP stream %u timed out after %" PRIu32 "ms, restoring '%s' (was %s)",
               stream_id_, timeout_ms_, restore_effect, was_on_ ? "ON" : "OFF");
      auto call = this->state_->make_call();
      call.set_effect(restore_effect);
      if (!was_on_) {
        call.set_state(false);
      }
      call.perform();
    }
    return false;
  }

  // Auto-activate effect when a DDP frame arrives while inactive
  if (auto_start_ && !active_.load(std::memory_order_acquire) &&
      frame_ready_.load(std::memory_order_acquire) && this->state_ != nullptr) {
    if (frame_pixels_ == 0) {
      init_strip_();
    }
    was_on_ = this->state_->current_values.is_on();
    prev_effect_name_ = get_cstr(this->state_->get_effect_name());
    auto_starting_ = true;
    auto_started_ = true;

    ESP_LOGD(TAG, "DDP stream %u received frame, auto-starting effect '%s' (prev '%s', was %s)",
             stream_id_, get_name(),
             prev_effect_name_.empty() ? "None" : prev_effect_name_.c_str(),
             was_on_ ? "ON" : "OFF");

    auto call = this->state_->make_call();
    call.set_state(true);
    call.set_effect(get_name());
    call.perform();
    return true;
  }

  return false;
}

// -------- AddressableLightEffect interface --------

void DdpLightEffect::start() {
  AddressableLightEffect::start();

  // Note: Renderer registration happens at codegen time (in Python __init__.py)
  // so that DdpComponent::setup() has complete renderer info for mDNS
  init_strip_();

  if (auto_starting_) {
    // Preserve the pending frame that triggered auto-start
    auto_starting_ = false;
    timed_out_ = false;
    last_frame_ms_ = millis();
  } else {
    auto_started_ = false;
    frame_ready_.store(false, std::memory_order_release);
    last_frame_ms_ = 0;
    // When timeout is enabled, start in fallback state so normal light color
    // shows immediately until the first DDP frame arrives.
    timed_out_ = (timeout_ms_ > 0);
  }
  pending_restore_ = false;
  fallback_color_applied_ = false;
  active_.store(true, std::memory_order_release);

  ESP_LOGI(TAG, "Started DDP light effect '%s' for stream %u (%zu LEDs, %s strip)",
           get_name(), stream_id_, frame_pixels_, supports_white_ ? "RGBW" : "RGB");
}

void DdpLightEffect::stop() {
  // Note: We don't unregister since registration is permanent (happens at codegen time)
  active_.store(false, std::memory_order_release);
  auto_starting_ = false;
  auto_started_ = false;
  pending_restore_ = false;
  frame_ready_.store(false, std::memory_order_release);

  ESP_LOGI(TAG, "Stopped DDP light effect '%s' for stream %u", get_name(), stream_id_);

  // Free frame buffer (RGBW = 4 bytes per pixel)
  if (frame_buffer_) {
    allocator_.deallocate(frame_buffer_, frame_pixels_ * 4);
    frame_buffer_ = nullptr;
  }

  AddressableLightEffect::stop();
}

void DdpLightEffect::apply(light::AddressableLight& it, const Color& current_color) {
  // MAIN THREAD CONTEXT - safe to call ESPHome APIs

  const uint32_t now = millis();

  // Check if we have a frame ready
  if (!frame_ready_.exchange(false, std::memory_order_acquire)) {
    if (timeout_ms_ == 0) {
      return;
    }

    if (!timed_out_ && (now - last_frame_ms_) >= timeout_ms_) {
      timed_out_ = true;
      fallback_color_applied_ = false;
      if (auto_started_) {
        pending_restore_ = true;
        if (parent_ != nullptr) {
          parent_->enable_loop();
        }
        return;
      }
      ESP_LOGD(TAG, "DDP stream %u timed out after %" PRIu32 "ms, reverting to light color",
               stream_id_, timeout_ms_);
    }

    if (timed_out_ && !auto_started_ &&
        (!fallback_color_applied_ || current_color != last_fallback_color_)) {
      it.all() = current_color;
      it.schedule_show();
      last_fallback_color_ = current_color;
      fallback_color_applied_ = true;
    }
    return;
  }

  if (!frame_buffer_ || frame_pixels_ == 0) return;

  // Record reception time on the main thread for idle timeout tracking
  last_frame_ms_ = now;
  if (timed_out_) {
    timed_out_ = false;
    fallback_color_applied_ = false;
    ESP_LOGD(TAG, "DDP stream %u active", stream_id_);
  }

  // Get LED count
  int num_leds = it.size();

  // Limit to available LEDs
  size_t leds_to_set = std::min((size_t)num_leds, frame_pixels_);

  // Apply RGBW pixels directly (buffer is always RGBW after on_data conversion)
  const uint8_t* data = frame_buffer_;
  for (size_t i = 0; i < leds_to_set; i++) {
    it[i] = Color(data[i * 4 + 0],  // R
                  data[i * 4 + 1],  // G
                  data[i * 4 + 2],  // B
                  data[i * 4 + 3]); // W
  }

  // Schedule LED update
  it.schedule_show();
}

}  // namespace ddp
}  // namespace esphome
