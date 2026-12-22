/**
 * @file        gpu/xenos/display_vblank.cpp
 * @brief       The vertical blanks of the monitor a window is on (gpu.vblank_follows_display)
 *
 * @license     BSD 3-Clause License, as the rest of the SDK (LICENSE in the project root). Added on
 *              the recomp branch of ElGuslml/rexglue-sdk (RECOMP.md).
 */

#include "gpu/xenos/display_vblank.h"

#include <rex/platform.h>

#if REX_PLATFORM_WIN32

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cwchar>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rex/logging/log_category.h>

#include <windows.h>

#include <dxgi.h>
#include <wrl/client.h>

namespace rex::gpu {

namespace {

/**
 * Under a variable refresh rate display's most, by this fraction (0.3 Hz at 120, 0.4 at 160): far
 * above the ticks' jitter and the clocks' drift, far below a frame rate anyone sees.
 */
constexpr f64 kVariableMargin = 0.0025;

/**
 * The display's refresh rate as the system keeps it (159.962 for a "160 Hz" monitor;
 * EnumDisplaySettings rounds it), 0 when unknown.
 */
f64 ExactRefresh(const wchar_t* device) {
  UINT32 path_count = 0;
  UINT32 mode_count = 0;
  if (GetDisplayConfigBufferSizes(QDC_ONLY_ACTIVE_PATHS, &path_count, &mode_count) !=
      ERROR_SUCCESS) {
    return 0.0;
  }
  std::vector<DISPLAYCONFIG_PATH_INFO> paths(path_count);
  std::vector<DISPLAYCONFIG_MODE_INFO> modes(mode_count);
  if (QueryDisplayConfig(QDC_ONLY_ACTIVE_PATHS, &path_count, paths.data(), &mode_count,
                         modes.data(), nullptr) != ERROR_SUCCESS) {
    return 0.0;
  }
  for (UINT32 i = 0; i < path_count; ++i) {
    DISPLAYCONFIG_SOURCE_DEVICE_NAME source = {};
    source.header.type = DISPLAYCONFIG_DEVICE_INFO_GET_SOURCE_NAME;
    source.header.size = sizeof(source);
    source.header.adapterId = paths[i].sourceInfo.adapterId;
    source.header.id = paths[i].sourceInfo.id;
    if (DisplayConfigGetDeviceInfo(&source.header) != ERROR_SUCCESS ||
        std::wcscmp(source.viewGdiDeviceName, device) != 0) {
      continue;
    }
    const DISPLAYCONFIG_RATIONAL& rate = paths[i].targetInfo.refreshRate;
    return rate.Denominator ? static_cast<f64>(rate.Numerator) / rate.Denominator : 0.0;
  }
  return 0.0;
}

Microsoft::WRL::ComPtr<IDXGIOutput> OutputForMonitor(IDXGIFactory1* factory, HMONITOR monitor) {
  Microsoft::WRL::ComPtr<IDXGIAdapter> adapter;
  for (UINT a = 0; SUCCEEDED(factory->EnumAdapters(a, adapter.ReleaseAndGetAddressOf())); ++a) {
    Microsoft::WRL::ComPtr<IDXGIOutput> output;
    for (UINT o = 0; SUCCEEDED(adapter->EnumOutputs(o, output.ReleaseAndGetAddressOf())); ++o) {
      DXGI_OUTPUT_DESC desc;
      if (SUCCEEDED(output->GetDesc(&desc)) && desc.Monitor == monitor) {
        return output;
      }
    }
  }
  return nullptr;
}

}  // namespace

struct DisplayVblank::Impl {
  std::mutex mutex;
  std::condition_variable cv;
  bool stop = false;
  Microsoft::WRL::ComPtr<IDXGIFactory1> factory;
  Microsoft::WRL::ComPtr<IDXGIOutput> output;
  HMONITOR monitor = nullptr;
  u32 hz = 0;
  std::atomic<u32> divisor{0};
  std::atomic<i64> period_ns{0};
  u64 count = 0;
  u64 seen = 0;
  std::chrono::steady_clock::time_point last;
  /** The intervals between the last vertical blanks counted, in nanoseconds. */
  std::array<i64, 64> intervals{};
  size_t intervals_next = 0;
  size_t intervals_filled = 0;
  /** The vertical blanks follow the frames: a variable refresh rate display. */
  bool variable = false;
  f64 exact_hz = 0.0;
  std::atomic<f64> timer_hz{0.0};
  std::thread thread;

  void Run() {
    std::unique_lock lock(mutex);
    while (!stop) {
      Microsoft::WRL::ComPtr<IDXGIOutput> waited_output = output;
      if (!waited_output) {
        cv.wait_for(lock, std::chrono::milliseconds(100));
        continue;
      }
      lock.unlock();
      const bool waited = SUCCEEDED(waited_output->WaitForVBlank());
      const auto now = std::chrono::steady_clock::now();
      lock.lock();
      if (!waited) {
        if (output == waited_output) {
          output.Reset();  // found again by the next Update
        }
        continue;
      }
      // A return well before a refresh period is not a vertical blank (a display that is off may
      // not wait at all).
      const std::chrono::nanoseconds period(period_ns.load(std::memory_order_relaxed));
      if (now - last >= period / 2) {
        intervals[intervals_next] =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now - last).count();
        intervals_next = (intervals_next + 1) % intervals.size();
        intervals_filled = std::min(intervals_filled + 1, intervals.size());
        last = now;
        ++count;
        cv.notify_all();
      } else {
        cv.wait_for(lock, std::chrono::milliseconds(1));
      }
    }
  }
};

DisplayVblank::DisplayVblank() : impl_(std::make_unique<Impl>()) {
  impl_->thread = std::thread([impl = impl_.get()] { impl->Run(); });
}

DisplayVblank::~DisplayVblank() {
  {
    std::scoped_lock lock(impl_->mutex);
    impl_->stop = true;
  }
  impl_->cv.notify_all();
  impl_->thread.join();
}

void DisplayVblank::Update(f64 guest_hz, void* window) {
  Impl& d = *impl_;
  HWND hwnd = static_cast<HWND>(window);
  HMONITOR monitor = hwnd ? MonitorFromWindow(hwnd, MONITOR_DEFAULTTONULL) : nullptr;
  MONITORINFOEXW info = {};
  info.cbSize = sizeof(info);
  DEVMODEW mode = {};
  mode.dmSize = sizeof(mode);
  u32 hz = 0;
  if (monitor && GetMonitorInfoW(monitor, &info) &&
      EnumDisplaySettingsW(info.szDevice, ENUM_CURRENT_SETTINGS, &mode) &&
      mode.dmDisplayFrequency > 1) {
    hz = mode.dmDisplayFrequency;
  }
  u32 divisor = hz ? static_cast<u32>(std::lround(hz / guest_hz)) : 0;
  if (divisor && std::abs(static_cast<f64>(hz) / divisor - guest_hz) > 0.02 * guest_hz) {
    divisor = 0;
  }
  std::scoped_lock lock(d.mutex);
  if (monitor != d.monitor || hz != d.hz) {
    d.variable = false;
    d.intervals_filled = 0;
    d.exact_hz = ExactRefresh(info.szDevice);
  }
  // Followed, a variable refresh rate display (G-Sync, FreeSync) refreshes when the game's frame
  // arrives, and the game waits for that refresh to start the next: each frame would take its
  // render time plus a refresh. Its vertical blanks then come well apart from the period of its
  // rate; the timer is kept for this display.
  const i64 period_ns = d.period_ns.load(std::memory_order_relaxed);
  if (d.output && d.divisor.load() && !d.variable && d.intervals_filled == d.intervals.size()) {
    std::array<i64, 64> sorted = d.intervals;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    const i64 median = sorted[sorted.size() / 2];
    if (median > period_ns * 115 / 100) {
      d.variable = true;
      REXGPU_INFO(
          "vblank_follows_display: the display's vertical blanks come every {:.2f} ms, not "
          "{:.2f}: a variable refresh rate",
          median / 1e6, period_ns / 1e6);
    }
  }
  if (d.variable) {
    divisor = 0;
  }
  const f64 display_hz = d.exact_hz > 0.0 ? d.exact_hz : static_cast<f64>(hz);
  const f64 timer_hz =
      d.variable && display_hz > 0.0 && guest_hz > display_hz * (1.0 - kVariableMargin)
          ? display_hz * (1.0 - kVariableMargin)
          : guest_hz;
  const bool timer_changed = timer_hz != d.timer_hz.load(std::memory_order_relaxed);
  d.timer_hz.store(timer_hz, std::memory_order_relaxed);
  if (monitor != d.monitor || (divisor && !d.output)) {
    d.output.Reset();
    d.intervals_filled = 0;
    if (monitor && divisor) {
      if (!d.factory || !d.factory->IsCurrent()) {
        d.factory.Reset();
        CreateDXGIFactory1(IID_PPV_ARGS(&d.factory));
      }
      d.output = d.factory ? OutputForMonitor(d.factory.Get(), monitor) : nullptr;
    }
  }
  if (!divisor) {
    d.output.Reset();
  }
  const u32 following = d.output ? divisor : 0;
  if (monitor != d.monitor || hz != d.hz || following != d.divisor.load() || timer_changed) {
    if (following) {
      std::string device;
      for (const wchar_t* c = info.szDevice; *c; ++c) {
        device += static_cast<char>(*c);  // "\\.\DISPLAY1"
      }
      REXGPU_INFO(
          "vblank_follows_display: following the display's vertical blank, {} at {} Hz, one in "
          "{} for {:.0f} Hz",
          device, hz, following, guest_hz);
    } else if (d.variable && timer_hz != guest_hz) {
      REXGPU_INFO(
          "vblank_follows_display: the timer at {:.2f} Hz, the display follows the game's frames "
          "up to its {:.3f} Hz and the frames come a little under that ({:.0f} chosen)",
          timer_hz, display_hz, guest_hz);
    } else {
      REXGPU_INFO("vblank_follows_display: the timer at {:.0f} Hz, the display {} Hz {}", guest_hz,
                  hz,
                  d.variable ? "follows the game's frames"
                  : divisor  ? "gives no vertical blank to wait for"
                             : "is not a whole multiple of it");
    }
  }
  d.monitor = monitor;
  d.hz = hz;
  d.divisor = following;
  d.period_ns = hz ? static_cast<i64>(1e9 / hz) : 0;
  d.cv.notify_all();
}

u32 DisplayVblank::GetDivisor() const {
  return impl_->divisor.load();
}

std::chrono::nanoseconds DisplayVblank::GetPeriod() const {
  return std::chrono::nanoseconds(impl_->period_ns.load());
}

f64 DisplayVblank::GetTimerHz() const {
  return impl_->timer_hz.load(std::memory_order_relaxed);
}

u64 DisplayVblank::Wait(std::chrono::nanoseconds timeout) {
  Impl& d = *impl_;
  std::unique_lock lock(d.mutex);
  d.cv.wait_for(lock, timeout, [&d] { return d.count != d.seen || d.stop; });
  const u64 blanks = d.count - d.seen;
  d.seen = d.count;
  return blanks;
}

}  // namespace rex::gpu

#elif REX_PLATFORM_MAC

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <mutex>

#include <rex/logging/log_category.h>

#include <CoreGraphics/CoreGraphics.h>
#include <CoreVideo/CoreVideo.h>

// CVDisplayLink is deprecated since macOS 15 in favour of CADisplayLink and CAMetalDisplayLink,
// which need a view or a layer of their own; it still works and needs neither.
#pragma clang diagnostic ignored "-Wdeprecated-declarations"

namespace rex::gpu {

namespace {

/**
 * The display to follow: the main display (the one with the menu bar; a Mac's own panel unless
 * another is chosen as main). The window's own screen would need AppKit, which may only be called
 * from the main thread (from this thread it raises an exception).
 */
CGDirectDisplayID DisplayOfWindow(void*) {
  return CGMainDisplayID();
}

}  // namespace

/**
 * macOS: a CVDisplayLink on the main display counts its vertical blanks (its callback runs on
 * CoreVideo's own high priority thread at each one). A display link follows the display it is set
 * to; Update moves it when the window changes display.
 */
struct DisplayVblank::Impl {
  std::mutex mutex;
  std::condition_variable cv;
  CVDisplayLinkRef link = nullptr;
  CGDirectDisplayID display = 0;
  f64 hz = 0.0;
  std::atomic<u32> divisor{0};
  std::atomic<i64> period_ns{0};
  std::atomic<f64> timer_hz{0.0};
  u64 count = 0;
  u64 seen = 0;

  static CVReturn Callback(CVDisplayLinkRef, const CVTimeStamp*, const CVTimeStamp*, CVOptionFlags,
                           CVOptionFlags*, void* context) {
    Impl& d = *static_cast<Impl*>(context);
    {
      std::scoped_lock lock(d.mutex);
      ++d.count;
    }
    d.cv.notify_all();
    return kCVReturnSuccess;
  }

  void Stop() {
    if (link) {
      CVDisplayLinkStop(link);
      CVDisplayLinkRelease(link);
      link = nullptr;
    }
  }
};

DisplayVblank::DisplayVblank() : impl_(std::make_unique<Impl>()) {}

DisplayVblank::~DisplayVblank() {
  impl_->Stop();
}

void DisplayVblank::Update(f64 guest_hz, void* window) {
  Impl& d = *impl_;
  const CGDirectDisplayID display = DisplayOfWindow(window);
  if (display != d.display || !d.link) {
    d.Stop();
    if (CVDisplayLinkCreateWithCGDisplay(display, &d.link) != kCVReturnSuccess) {
      d.link = nullptr;
    } else {
      CVDisplayLinkSetOutputCallback(d.link, &Impl::Callback, &d);
      if (CVDisplayLinkStart(d.link) != kCVReturnSuccess) {
        d.Stop();
      }
    }
  }
  f64 hz = 0.0;
  if (d.link) {
    const CVTime period = CVDisplayLinkGetNominalOutputVideoRefreshPeriod(d.link);
    if (!(period.flags & kCVTimeIsIndefinite) && period.timeValue > 0) {
      hz = static_cast<f64>(period.timeScale) / static_cast<f64>(period.timeValue);
    }
  }
  u32 divisor = hz > 1.0 ? static_cast<u32>(std::lround(hz / guest_hz)) : 0;
  if (divisor && std::abs(hz / divisor - guest_hz) > 0.02 * guest_hz) {
    divisor = 0;
  }
  if (!d.link) {
    divisor = 0;
  }
  if (display != d.display || std::abs(hz - d.hz) > 0.01 || divisor != d.divisor.load()) {
    if (divisor) {
      REXGPU_INFO(
          "vblank_follows_display: following the display's vertical blank (CVDisplayLink), "
          "display {} at {:.3f} Hz, one in {} for {:.0f} Hz",
          display, hz, divisor, guest_hz);
    } else {
      REXGPU_INFO("vblank_follows_display: the timer at {:.0f} Hz, the display {} at {:.3f} Hz {}",
                  guest_hz, display, hz,
                  d.link ? "is not a whole multiple of it" : "gives no display link");
    }
  }
  d.display = display;
  d.hz = hz;
  d.divisor = divisor;
  d.period_ns = hz > 0.0 ? static_cast<i64>(1e9 / hz) : 0;
  d.timer_hz.store(guest_hz, std::memory_order_relaxed);
}

u32 DisplayVblank::GetDivisor() const {
  return impl_->divisor.load();
}

std::chrono::nanoseconds DisplayVblank::GetPeriod() const {
  return std::chrono::nanoseconds(impl_->period_ns.load());
}

f64 DisplayVblank::GetTimerHz() const {
  return impl_->timer_hz.load(std::memory_order_relaxed);
}

u64 DisplayVblank::Wait(std::chrono::nanoseconds timeout) {
  Impl& d = *impl_;
  std::unique_lock lock(d.mutex);
  d.cv.wait_for(lock, timeout, [&d] { return d.count != d.seen; });
  const u64 blanks = d.count - d.seen;
  d.seen = d.count;
  return blanks;
}

}  // namespace rex::gpu

#else  // REX_PLATFORM_WIN32

namespace rex::gpu {

struct DisplayVblank::Impl {};

DisplayVblank::DisplayVblank() = default;
DisplayVblank::~DisplayVblank() = default;

void DisplayVblank::Update(f64, void*) {}

u32 DisplayVblank::GetDivisor() const {
  return 0;
}

std::chrono::nanoseconds DisplayVblank::GetPeriod() const {
  return std::chrono::nanoseconds(0);
}

f64 DisplayVblank::GetTimerHz() const {
  return 0.0;
}

u64 DisplayVblank::Wait(std::chrono::nanoseconds) {
  return 0;
}

}  // namespace rex::gpu

#endif  // REX_PLATFORM_WIN32
