/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include "qrb_camera/dma_buffer_pool.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

void check(bool ok, const char * message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}
int fd_count()
{
  auto * dir = opendir("/proc/self/fd");
  int count = 0;
  while (readdir(dir)) {
    ++count;
  }
  closedir(dir);
  return count;
}
int main()
{
  using namespace qrb_camera;
  if (access("/dev/dma_heap/system", R_OK | W_OK) != 0) {
    return 77;
  }
  try {
    const int initial_fds = fd_count();
    for (const auto & encoding : {"rgb8", "bgr8", "16UC1", "mono8", "mono16"}) {
      const auto layout = image_layout(129, 33, encoding);
      unsigned int bpp =
          std::string(encoding) == "mono8" ?
              1 :
              (std::string(encoding) == "rgb8" || std::string(encoding) == "bgr8" ? 3 : 2);
      const unsigned int row_bytes = 129 * bpp;
      const unsigned int src_stride = row_bytes + 7;
      std::vector<uint8_t> source(src_stride * 33, 0xab);
      auto pool = std::make_unique<DmaBufferPool>("/dev/dma_heap/system", layout.size, 2);
      auto first = pool->acquire();
      auto second = pool->acquire();
      check(first && second && !pool->acquire(), "pool exhaustion");
      first->copy_rows(source.data(), source.size(), src_stride, row_bytes, 33, layout.stride);
      auto consumer = first;
      first.reset();
      check(!pool->acquire(), "reuse while another consumer holds frame");
      dma_buf_sync sync{};
      sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
      check(ioctl(consumer->fd, DMA_BUF_IOCTL_SYNC, &sync) == 0, "read sync start");
      for (unsigned int row = 0; row < 33; ++row) {
        check(std::memcmp(consumer->data + row * layout.stride, source.data() + row * src_stride,
                  row_bytes) == 0,
            "row contents");
        for (unsigned int col = row_bytes; col < layout.stride; ++col) {
          check(consumer->data[row * layout.stride + col] == 0, "row padding");
        }
      }
      for (size_t i = 33 * layout.stride; i < layout.size; ++i) {
        check(consumer->data[i] == 0, "allocation padding");
      }
      sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
      check(ioctl(consumer->fd, DMA_BUF_IOCTL_SYNC, &sync) == 0, "read sync end");
      bool rejected = false;
      try {
        consumer->copy_rows(source.data(), 1, src_stride, row_bytes, 33, layout.stride);
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      check(rejected, "short source rejected");
      const int retained_fd = consumer->fd;
      pool.reset();
      check(fcntl(retained_fd, F_GETFD) != -1, "fd valid after pool shutdown");
      second.reset();
      consumer.reset();
      check(fcntl(retained_fd, F_GETFD) == -1, "fd closes after final lease");
    }
    for (int i = 0; i < 100; ++i) {
      DmaBufferPool pool("/dev/dma_heap/system", 4096, 2);
      auto lease = pool.acquire();
      auto fd = lease->fd;
      lease.reset();
      check(pool.acquire()->fd == fd, "buffer reused after final release");
    }
    {
      DmaBufferPool pool("/dev/dma_heap/system", 8192, 1);
      auto lease = pool.acquire();
      lease->write_cpu(100, [](uint8_t * out, size_t used) { std::memset(out, 0x5a, used); });
      check(lease->data[99] == 0x5a && lease->data[100] == 0 && lease->data[8191] == 0,
          "write_"
          "cpu");
      bool thrown = false;
      try {
        lease->write_cpu(10, [](uint8_t *, size_t) { throw std::runtime_error("x"); });
      } catch (const std::runtime_error &) {
        thrown = true;
      }
      check(thrown, "write_cpu propagates writer failure");
      check(!pool.acquire(), "pointcloud-style pool exhausts instead of blocking");
    }
    check(fd_count() == initial_fds, "fd leak");
    std::cout << "PASS: layouts, padded copies, bounds, multi-consumer retention, exhaustion, "
                 "shutdown, reuse, fd counts\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
