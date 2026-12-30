// © Copyright 2025 Stuart Parmenter
// SPDX-License-Identifier: MIT
//
// Standalone DDP light renderer - streams DDP directly to AddressableLight
// without requiring a light effect entry.

#include "ddp_light.h"
#include "esphome/components/ddp/ddp_pixel_convert.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include <algorithm>
#include <cinttypes>
#include <cstring>

namespace esphome {
namespace ddp {

static const char* TAG = "ddp.light";

light::AddressableLight* DdpLight::get_addressable_() const {
  if (!light_state_) return nullptr;
  return static_cast<light::AddressableLight*>(light_state_->get_output());
}

void DdpLight::init_strip_() {
  auto* it = get_addressable_();
  if (!it) return;

  frame_pixels_ = (size_t)it->size();
  auto traits = it->get_traits();
  supports_white_ = traits.supports_color_mode(light::ColorMode::RGB_WHITE);
}

void DdpLight::free_buffer_() {
  if (frame_buffer_) {
    allocator_.deallocate(frame_buffer_, frame_pixels_ * 4);
    frame_buffer_ = nullptr;
  }
}

void DdpLight::set_enabled(bool enabled) {
  enabled_.store(enabled, std::memory_order_release);
  if (!enabled) {
    frame_ready_.store(false, std::memory_order_release);
    if (ddp_active_) {
      restore_light_();
    }
  }
}

void DdpLight::restore_light_() {
  ddp_active_ = false;
  if (light_state_) {
    auto call = light_state_->make_call();
    call.set_state(was_on_);
    call.set_transition_length(0);
    call.perform();
  }
}

void DdpLight::setup() {
  init_strip_();
  ESP_LOGI(TAG, "Initialized DDP light '%s' for stream %u (%zu LEDs, %s, timeout=%" PRIu32 "ms)",
           get_name(), stream_id_, frame_pixels_,
           supports_white_ ? "RGBW" : "RGB", timeout_ms_);
}

void DdpLight::dump_config() {
  ESP_LOGCONFIG(TAG, "DDP Light:");
  ESP_LOGCONFIG(TAG, "  Stream ID: %u", stream_id_);
  ESP_LOGCONFIG(TAG, "  LEDs: %zu (%s)", frame_pixels_, supports_white_ ? "RGBW" : "RGB");
  ESP_LOGCONFIG(TAG, "  Timeout: %" PRIu32 "ms", timeout_ms_);
}

// -------- DdpRenderer interface (UDP TASK CONTEXT) --------

void DdpLight::on_data(size_t offset_px, const uint8_t* pixels,
                       PixelFormat format, size_t pixel_count) {
  // UDP TASK CONTEXT - no ESPHome APIs allowed!

  if (!enabled_.load(std::memory_order_acquire)) {
    return;
  }

  if (!frame_buffer_ && frame_pixels_ > 0) {
    frame_buffer_ = allocator_.allocate(frame_pixels_ * 4);  // RGBW
    if (!frame_buffer_) {
      return;
    }
    std::memset(frame_buffer_, 0, frame_pixels_ * 4);
  }

  if (!frame_buffer_ || frame_pixels_ == 0) return;

  if (offset_px + pixel_count > frame_pixels_) {
    return;
  }

  uint8_t* dst_rgbw = frame_buffer_ + (offset_px * 4);
  RGBWMode mode = supports_white_ ? RGBWMode::ACCURATE : RGBWMode::NONE;

  if (format == PixelFormat::RGBW) {
    std::memcpy(dst_rgbw, pixels, pixel_count * 4);
  } else if (format == PixelFormat::RGB888) {
    convert_rgb888_to_rgbw(dst_rgbw, pixels, pixel_count, mode);
  } else if (format == PixelFormat::RGB565_BE || format == PixelFormat::RGB565_LE) {
    const bool src_big_endian = (format == PixelFormat::RGB565_BE);
    convert_rgb565_to_rgbw(dst_rgbw, pixels, pixel_count, src_big_endian, mode);
  }
}

void DdpLight::on_push() {
  // UDP TASK CONTEXT - just set atomic flag
  if (!enabled_.load(std::memory_order_acquire)) {
    return;
  }
  frame_ready_.store(true, std::memory_order_release);
}

bool DdpLight::get_dimensions(int* w, int* h) const {
  auto* it = get_addressable_();
  if (it) {
    if (w) *w = it->size();
    if (h) *h = 1;
    return true;
  }
  return false;
}

const char* DdpLight::get_name() const {
  if (light_state_) {
    return light_state_->get_name_to(name_buf_).c_str();
  }
  return "ddp_light";
}

// -------- Main-thread render & timeout loop (called from DdpComponent::loop()) --------

bool DdpLight::renderer_loop() {
  if (!enabled_.load(std::memory_order_acquire)) {
    frame_ready_.store(false, std::memory_order_release);
    if (ddp_active_) {
      restore_light_();
    }
    return false;
  }

  const uint32_t now = millis();

  if (frame_ready_.exchange(false, std::memory_order_acquire)) {
    auto* it = get_addressable_();
    if (!it || !frame_buffer_ || frame_pixels_ == 0) {
      return false;
    }

    if (!ddp_active_) {
      ddp_active_ = true;
      was_on_ = light_state_->current_values.is_on();
      if (!was_on_) {
        auto call = light_state_->make_call();
        call.set_state(true);
        call.set_transition_length(0);
        call.perform();
      }
      ESP_LOGD(TAG, "DDP stream %u active (light was %s)", stream_id_, was_on_ ? "ON" : "OFF");
    }

    last_frame_ms_ = now;

    size_t leds_to_set = std::min((size_t)it->size(), frame_pixels_);
    const uint8_t* data = frame_buffer_;
    for (size_t i = 0; i < leds_to_set; i++) {
      (*it)[i] = Color(data[i * 4 + 0],   // R
                        data[i * 4 + 1],   // G
                        data[i * 4 + 2],   // B
                        data[i * 4 + 3]);  // W
    }
    it->schedule_show();
    return true;
  }

  if (ddp_active_ && timeout_ms_ > 0) {
    if ((now - last_frame_ms_) >= timeout_ms_) {
      ESP_LOGD(TAG, "DDP stream %u timed out after %" PRIu32 "ms, restoring light (%s)",
               stream_id_, timeout_ms_, was_on_ ? "ON" : "OFF");
      restore_light_();
      return false;
    }
    // Keep DdpComponent::loop() awake until timeout expires
    return true;
  }

  return false;
}

// -------- DdpLightEnabledSwitch --------

void DdpLightEnabledSwitch::setup() {
  bool initial_state = this->get_initial_state_with_restore_mode().value_or(true);
  if (parent_) {
    parent_->set_enabled(initial_state);
  }
  this->publish_state(initial_state);
}

void DdpLightEnabledSwitch::write_state(bool state) {
  if (parent_) {
    parent_->set_enabled(state);
  }
  this->publish_state(state);
}

}  // namespace ddp
}  // namespace esphome
