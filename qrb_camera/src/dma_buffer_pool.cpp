/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include "qrb_camera/dma_buffer_pool.hpp"

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <climits>
#include <cstring>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <vector>

namespace qrb_camera
{
namespace
{
std::size_t align_size(std::size_t value, std::size_t alignment)
{
  return (value + alignment - 1) / alignment * alignment;
}
void check_ioctl(int fd, unsigned long request, void * arg, const char * operation)
{
  int result;
  do {
    result = ioctl(fd, request, arg);
  } while (result < 0 && errno == EINTR);
  if (result < 0) {
    throw std::system_error(errno, std::generic_category(), operation);
  }
}
}  // namespace

ImageLayout image_layout(uint32_t width, uint32_t height, const std::string & encoding)
{
  if (width == 0 || height == 0 || width > 16384 || height > 16384) {
    throw std::invalid_argument("invalid image dimensions");
  }
  unsigned int bpp;
  if (encoding == "rgb8" || encoding == "bgr8") {
    bpp = 3;
  } else if (encoding == "16UC1" || encoding == "mono16") {
    bpp = 2;
  } else if (encoding == "mono8") {
    bpp = 1;
  } else {
    throw std::invalid_argument("unsupported RealSense encoding: " + encoding);
  }
  auto stride = align_size(width, 128) * bpp;
  auto slice = align_size(height, 32);
  auto allocation_width = align_size(width, bpp == 3 ? 256 : 128);
  auto size = align_size(allocation_width * slice * bpp, 4096);
  if (size > INT_MAX) {
    throw std::invalid_argument("image exceeds DmaBuffer size limit");
  }
  return {static_cast<uint32_t>(stride), static_cast<uint32_t>(slice), size};
}

DmaBufferPool::Buffer::~Buffer()
{
  if (data != nullptr) {
    munmap(data, size);
  }
  if (fd >= 0) {
    close(fd);
  }
}

void DmaBufferPool::Buffer::copy_rows(const void * source,
    std::size_t source_size,
    std::size_t source_stride,
    std::size_t row_bytes,
    uint32_t height,
    std::size_t destination_stride)
{
  if (!source || !data || !height || !row_bytes || source_stride < row_bytes ||
      destination_stride < row_bytes || row_bytes > source_size ||
      (height - 1) > (source_size - row_bytes) / source_stride ||
      destination_stride > size / height) {
    throw std::invalid_argument("invalid image copy bounds");
  }
  dma_buf_sync sync{};
  sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE;
  check_ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync, "DMA-BUF CPU write start");
  std::memset(data, 0, size);
  for (uint32_t row = 0; row < height; ++row) {
    std::memcpy(data + row * destination_stride,
        static_cast<const uint8_t *>(source) + row * source_stride, row_bytes);
  }
  sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE;
  check_ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync, "DMA-BUF CPU write end");
}

void DmaBufferPool::Buffer::write_cpu(std::size_t used,
    const std::function<void(uint8_t *, std::size_t)> & writer)
{
  if (!data || used == 0 || used > size || !writer) {
    throw std::invalid_argument("invalid DMA-BUF CPU write bounds");
  }
  dma_buf_sync sync{};
  sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE;
  check_ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync, "DMA-BUF CPU write start");
  std::exception_ptr failure;
  try {
    std::memset(data + used, 0, size - used);
    writer(data, used);
  } catch (...) {
    failure = std::current_exception();
  }
  sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE;
  check_ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync, "DMA-BUF CPU write end");
  if (failure) {
    std::rethrow_exception(failure);
  }
}

struct DmaBufferPool::State
{
  std::mutex mutex;
  std::vector<std::unique_ptr<Buffer>> buffers;
  std::vector<bool> busy;
};

DmaBufferPool::DmaBufferPool(const std::string & heap, std::size_t size, uint32_t count)
  : state_(std::make_shared<State>())
{
  if (!size || size > INT_MAX || count == 0 || count > 64) {
    throw std::invalid_argument("invalid DMA-BUF pool size/count");
  }
  int heap_fd = open(heap.c_str(), O_RDONLY | O_CLOEXEC);
  if (heap_fd < 0) {
    throw std::system_error(errno, std::generic_category(), "open DMA heap " + heap);
  }
  try {
    state_->busy.resize(count, false);
    for (uint32_t i = 0; i < count; ++i) {
      auto buffer = std::make_unique<Buffer>();
      dma_heap_allocation_data allocation{};
      allocation.len = size;
      allocation.fd_flags = O_RDWR | O_CLOEXEC;
      check_ioctl(heap_fd, DMA_HEAP_IOCTL_ALLOC, &allocation, "allocate DMA-BUF");
      buffer->fd = static_cast<int>(allocation.fd);
      buffer->size = size;
      void * address = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, buffer->fd, 0);
      if (address == MAP_FAILED) {
        throw std::system_error(errno, std::generic_category(), "map DMA-BUF");
      }
      buffer->data = static_cast<uint8_t *>(address);
      state_->buffers.push_back(std::move(buffer));
    }
  } catch (...) {
    close(heap_fd);
    throw;
  }
  close(heap_fd);
}

std::shared_ptr<DmaBufferPool::Buffer> DmaBufferPool::acquire()
{
  auto state = state_;
  std::lock_guard<std::mutex> lock(state->mutex);
  for (std::size_t i = 0; i < state->buffers.size(); ++i) {
    if (!state->busy[i]) {
      state->busy[i] = true;
      return std::shared_ptr<Buffer>(state->buffers[i].get(), [state, i](Buffer *) {
        std::lock_guard<std::mutex> release_lock(state->mutex);
        state->busy[i] = false;
      });
    }
  }
  return nullptr;
}
}  // namespace qrb_camera
