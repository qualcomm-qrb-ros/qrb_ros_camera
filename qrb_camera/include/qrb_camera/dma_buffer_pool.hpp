/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#ifndef QRB_CAMERA__DMA_BUFFER_POOL_HPP_
#define QRB_CAMERA__DMA_BUFFER_POOL_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace qrb_camera
{
struct ImageLayout
{
  uint32_t stride;
  uint32_t slice;
  std::size_t size;
};

// Matches the QRB adapted Image layout, which has no explicit stride field.
ImageLayout image_layout(uint32_t width, uint32_t height, const std::string & encoding);

class DmaBufferPool
{
public:
  struct Buffer
  {
    int fd{-1};
    uint8_t * data{nullptr};
    std::size_t size{0};
    ~Buffer();
    Buffer() = default;
    Buffer(const Buffer &) = delete;
    Buffer & operator=(const Buffer &) = delete;

    // Copies active rows and zeros all destination padding under CPU WRITE sync.
    void copy_rows(const void * source,
        std::size_t source_size,
        std::size_t source_stride,
        std::size_t row_bytes,
        uint32_t height,
        std::size_t destination_stride);

    // Runs `writer(data, used)` under CPU WRITE sync; bytes beyond `used` are zeroed.
    // The END sync is issued even if the writer throws.
    void write_cpu(std::size_t used, const std::function<void(uint8_t *, std::size_t)> & writer);
  };

  DmaBufferPool(const std::string & heap, std::size_t size, uint32_t count);
  // A lease keeps the whole pool alive, including after camera shutdown.
  std::shared_ptr<Buffer> acquire();

private:
  struct State;
  std::shared_ptr<State> state_;
};
}  // namespace qrb_camera
#endif
