#include "ws_spi.h"
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_heap_caps.h>

static const int LEAD = 4;     // leading low bytes
static const int TRAIL = 128;  // >300 us low = latch/reset (128 B * 2.5 us)
static const uint8_t ENC2[4] = {0x88, 0x8C, 0xC8, 0xCC};  // 2 LED bits -> 1 SPI byte
// byte order on the wire for each colour order: index into {r,g,b}
static const uint8_t ORDER[6][3] = {{1, 0, 2}, {0, 1, 2}, {2, 0, 1}, {0, 2, 1}, {1, 2, 0}, {2, 1, 0}};

bool WsSpi::begin(int pin, int numLeds, uint8_t colorOrder) {
  end();
  n_ = numLeds;
  pin_ = pin;
  order_ = colorOrder < 6 ? colorOrder : 0;
  bufLen_ = LEAD + (size_t)n_ * 12 + TRAIL;

  px_ = (uint8_t*)calloc(n_ * 3, 1);
  for (int i = 0; i < 2; i++) buf_[i] = (uint8_t*)heap_caps_calloc(bufLen_, 1, MALLOC_CAP_DMA);
  trans_ = calloc(2, sizeof(spi_transaction_t));
  if (!px_ || !buf_[0] || !buf_[1] || !trans_) {
    end();
    return false;
  }

  spi_bus_config_t bus = {};
  bus.mosi_io_num = pin;
  bus.miso_io_num = -1;
  bus.sclk_io_num = -1;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = bufLen_;
  if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
    end();
    return false;
  }
  spi_device_interface_config_t dc = {};
  dc.clock_speed_hz = 3200000;
  dc.mode = 0;
  dc.spics_io_num = -1;
  dc.queue_size = 2;
  spi_device_handle_t h;
  if (spi_bus_add_device(SPI2_HOST, &dc, &h) != ESP_OK) {
    spi_bus_free(SPI2_HOST);
    end();
    return false;
  }
  dev_ = h;
  return true;
}

void WsSpi::end() {
  if (dev_) {
    if (inflight_) {
      spi_transaction_t* r;
      spi_device_get_trans_result((spi_device_handle_t)dev_, &r, portMAX_DELAY);
      inflight_ = false;
    }
    spi_bus_remove_device((spi_device_handle_t)dev_);
    spi_bus_free(SPI2_HOST);
    dev_ = nullptr;
    if (pin_ >= 0) {
      gpio_reset_pin((gpio_num_t)pin_);
      pinMode(pin_, OUTPUT);
      digitalWrite(pin_, LOW);
    }
  }
  free(px_);
  px_ = nullptr;
  for (auto& b : buf_) {
    heap_caps_free(b);
    b = nullptr;
  }
  free(trans_);
  trans_ = nullptr;
  n_ = 0;
}

void WsSpi::set(int i, uint8_t r, uint8_t g, uint8_t b) {
  if (i < 0 || i >= n_) return;
  uint8_t* p = px_ + i * 3;
  p[0] = r;
  p[1] = g;
  p[2] = b;
}

void WsSpi::clear() {
  if (px_) memset(px_, 0, n_ * 3);
}

void WsSpi::show() {
  if (!dev_) return;
  // Encode into the buffer that is NOT being transmitted
  uint8_t* out = buf_[cur_] + LEAD;
  const uint8_t* ord = ORDER[order_];
  for (int i = 0; i < n_; i++) {
    const uint8_t* p = px_ + i * 3;
    for (int c = 0; c < 3; c++) {
      uint8_t v = p[ord[c]];
      *out++ = ENC2[v >> 6];
      *out++ = ENC2[(v >> 4) & 3];
      *out++ = ENC2[(v >> 2) & 3];
      *out++ = ENC2[v & 3];
    }
  }
  spi_device_handle_t h = (spi_device_handle_t)dev_;
  if (inflight_) {  // previous frame (incl. its latch gap) must finish first
    spi_transaction_t* r;
    spi_device_get_trans_result(h, &r, portMAX_DELAY);
  }
  spi_transaction_t* t = (spi_transaction_t*)trans_ + cur_;
  memset(t, 0, sizeof(*t));
  t->length = bufLen_ * 8;
  t->tx_buffer = buf_[cur_];
  inflight_ = spi_device_queue_trans(h, t, portMAX_DELAY) == ESP_OK;
  cur_ ^= 1;
}
