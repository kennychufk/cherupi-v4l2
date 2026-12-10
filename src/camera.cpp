#include "camera.hpp"

#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>

#include "sensor_mode.hpp"

namespace {

// Monotonic microseconds. Used for the capture watchdog rather than the
// hardware timestamp, because a stalled frontend stops producing hardware
// timestamps at all — the whole point is to measure their absence.
uint64_t nowMonotonicUs() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

// The value type of FrameDurationLimits: libcamera::Span<const int64_t, 2>
// before the RPi 0.7.2+rpt20261009 package, std::span<const int64_t, 2> from
// it on. The old Span does not accept a std::span, so name it through the
// control.
using FrameDurationSpan =
    decltype(libcamera::controls::FrameDurationLimits)::type;

}  // namespace

Camera::Camera(uint32_t id, std::shared_ptr<libcamera::Camera> cam,
               const CameraConfig& cfg, std::string model)
    : camera_id(id), model(std::move(model)), lcam(std::move(cam)), config(cfg) {}

Camera::~Camera() {
  stop();
  unconfigure();
}

bool Camera::configure(size_t buffer_count) {
  if (state != CameraState::IDLE) {
    LOG_ERROR("Camera", "Camera " + std::to_string(camera_id) + " is not idle");
    return false;
  }

  if (lcam->acquire() < 0) {
    LOG_ERROR("Camera",
              "Failed to acquire camera " + std::to_string(camera_id));
    return false;
  }
  lcam_acquired_ = true;

  cam_config = lcam->generateConfiguration(
      {libcamera::StreamRole::VideoRecording, libcamera::StreamRole::Raw});
  if (!cam_config) {
    LOG_ERROR("Camera", "Failed to generate configuration for camera " +
                            std::to_string(camera_id));
    releaseConfiguredResources();
    return false;
  }

  libcamera::StreamConfiguration& stream_cfg = cam_config->at(0);
  stream_cfg.pixelFormat = libcamera::formats::YUV420;
  stream_cfg.size = libcamera::Size(config.outWidth(), config.outHeight());
  stream_cfg.bufferCount = static_cast<unsigned int>(buffer_count);
  if (!config.color_space.empty()) {
    if (config.color_space == "sycc") {
      stream_cfg.colorSpace = libcamera::ColorSpace::Sycc;
    } else if (config.color_space == "smpte170m") {
      stream_cfg.colorSpace = libcamera::ColorSpace::Smpte170m;
    } else if (config.color_space == "rec709") {
      stream_cfg.colorSpace = libcamera::ColorSpace::Rec709;
    } else {
      LOG_ERROR("Camera", "Camera " + std::to_string(camera_id) +
                              ": unknown color_space '" + config.color_space +
                              "' (sycc, smpte170m, rec709)");
      releaseConfiguredResources();
      return false;
    }
  }

  // Raw stream + sensorConfig together force the PiSP backend to select the
  // native sensor mode for this resolution. pixelFormat Bayer order is ignored
  // by the pipeline handler (it substitutes the correct order); bit depth and
  // packing are what matter for mode selection. The bit depth is the mode's
  // own, looked up in the Raw stream's advertised formats: it varies per mode
  // (IMX477: 1332x990 is 10-bit, 2028x1080 and up are 12-bit), and a
  // bitDepth/outputSize pair that is not a mode is rejected as invalid.
  if (cam_config->size() > 1) {
    libcamera::StreamConfiguration& raw_cfg = cam_config->at(1);

    std::vector<sensor_mode::RawFormat> raw_formats;
    const libcamera::StreamFormats& advertised = raw_cfg.formats();
    for (const libcamera::PixelFormat& pf : advertised.pixelformats()) {
      sensor_mode::RawFormat fmt{pf.toString(), {}};
      for (const libcamera::Size& s : advertised.sizes(pf)) {
        fmt.sizes.push_back({s.width, s.height});
      }
      raw_formats.push_back(std::move(fmt));
    }

    libcamera::PixelFormat raw_format = libcamera::formats::SBGGR10_CSI2P;
    unsigned bit_depth = 10;
    if (!raw_formats.empty()) {
      auto mode = sensor_mode::selectRawMode(raw_formats, config.width,
                                             config.height);
      if (!mode) {
        LOG_ERROR("Camera", "Camera " + std::to_string(camera_id) + ": " +
                                std::to_string(config.width) + "x" +
                                std::to_string(config.height) +
                                " is not a native sensor mode (available: " +
                                sensor_mode::describe(raw_formats) + ")");
        releaseConfiguredResources();
        return false;
      }
      raw_format = libcamera::PixelFormat::fromString(mode->format);
      bit_depth = mode->bit_depth;
      raw_bit_depth_ = bit_depth;
      LOG_INFO("Camera", "Camera " + std::to_string(camera_id) +
                             " sensor mode: " + std::to_string(config.width) +
                             "x" + std::to_string(config.height) + " " +
                             mode->format);
    }

    raw_cfg.size = libcamera::Size(config.width, config.height);
    raw_cfg.pixelFormat = raw_format;
    // For stacking, ask for the raw stream unpacked to 16 bits. With a packed
    // or default format the Pi 5 frontend writes PISP_COMP1, a lossy
    // compression whose error would be stacked along with the signal. The
    // 16-bit format only changes the buffer layout; the sensor mode (and so
    // the bit depth) is still pinned through sensorConfig below.
    if (config.raw) raw_cfg.pixelFormat = libcamera::formats::SBGGR16;
    raw_cfg.bufferCount = static_cast<unsigned int>(buffer_count);

    cam_config->sensorConfig = libcamera::SensorConfiguration();
    cam_config->sensorConfig->outputSize = libcamera::Size(config.width, config.height);
    cam_config->sensorConfig->bitDepth = bit_depth;
  }

  libcamera::CameraConfiguration::Status status = cam_config->validate();
  if (status == libcamera::CameraConfiguration::Invalid) {
    LOG_ERROR("Camera", "Camera " + std::to_string(camera_id) +
                            " configuration is invalid");
    releaseConfiguredResources();
    return false;
  }
  if (status == libcamera::CameraConfiguration::Adjusted) {
    LOG_WARN("Camera", "Camera " + std::to_string(camera_id) +
                           " configuration was adjusted: format=" +
                           stream_cfg.pixelFormat.toString() + " size=" +
                           std::to_string(stream_cfg.size.width) + "x" +
                           std::to_string(stream_cfg.size.height));
    if (config.output_width || config.output_height) {
      config.output_width = stream_cfg.size.width;
      config.output_height = stream_cfg.size.height;
    } else {
      config.width = stream_cfg.size.width;
      config.height = stream_cfg.size.height;
    }
  }
  if (cam_config->size() > 1) {
    sensor_mode_.width = cam_config->at(1).size.width;
    sensor_mode_.height = cam_config->at(1).size.height;
  } else {
    sensor_mode_ = config;
  }

  if (lcam->configure(cam_config.get()) < 0) {
    LOG_ERROR("Camera",
              "Failed to configure camera " + std::to_string(camera_id));
    releaseConfiguredResources();
    return false;
  }

  allocator = std::make_unique<libcamera::FrameBufferAllocator>(lcam);
  libcamera::Stream* stream = stream_cfg.stream();
  if (allocator->allocate(stream) < 0) {
    LOG_ERROR("Camera", "Failed to allocate buffers for camera " +
                            std::to_string(camera_id));
    releaseConfiguredResources();
    return false;
  }

  raw_stream_ = (cam_config->size() > 1) ? cam_config->at(1).stream() : nullptr;
  if (raw_stream_ && allocator->allocate(raw_stream_) < 0) {
    LOG_ERROR("Camera", "Failed to allocate raw buffers for camera " +
                            std::to_string(camera_id));
    releaseConfiguredResources();
    return false;
  }

  const auto& buffers = allocator->buffers(stream);
  mapped_planes.resize(buffers.size());
  mmap_regions.resize(buffers.size());
  requests.reserve(buffers.size());

  const bool map_raw = config.raw && raw_stream_;
  if (map_raw) raw_mapped_planes_.resize(buffers.size());
  for (size_t i = 0; i < buffers.size(); ++i) {
    libcamera::FrameBuffer* buf = buffers[i].get();
    if (!mapBuffer(buf, mapped_planes[i], mmap_regions[i])) {
      releaseConfiguredResources();
      return false;
    }
    if (map_raw) {
      const auto& raw_bufs = allocator->buffers(raw_stream_);
      if (i >= raw_bufs.size() ||
          !mapBuffer(raw_bufs[i].get(), raw_mapped_planes_[i], mmap_regions[i])) {
        releaseConfiguredResources();
        return false;
      }
    }

    auto req = lcam->createRequest(static_cast<uint64_t>(i));
    if (!req) {
      LOG_ERROR("Camera", "Failed to create request for camera " +
                              std::to_string(camera_id));
      releaseConfiguredResources();
      return false;
    }
    if (req->addBuffer(stream, buf) < 0) {
      LOG_ERROR("Camera", "Failed to add buffer to request for camera " +
                              std::to_string(camera_id));
      releaseConfiguredResources();
      return false;
    }
    if (raw_stream_) {
      const auto& raw_bufs = allocator->buffers(raw_stream_);
      if (i < raw_bufs.size() && req->addBuffer(raw_stream_, raw_bufs[i].get()) < 0) {
        LOG_ERROR("Camera", "Failed to add raw buffer to request for camera " +
                                std::to_string(camera_id));
        releaseConfiguredResources();
        return false;
      }
    }
    requests.push_back(std::move(req));
  }

  state = CameraState::CONFIGURED;
  if (map_raw) {
    const libcamera::StreamConfiguration& raw_cfg = cam_config->at(1);
    raw_info_ = {true, raw_cfg.pixelFormat.toString(), raw_cfg.size.width,
                 raw_cfg.size.height, raw_cfg.stride, raw_bit_depth_};
    LOG_INFO("Camera", "Camera " + std::to_string(camera_id) + " raw stream: " +
                           raw_cfg.toString() + " stride=" +
                           std::to_string(raw_cfg.stride) + " (" +
                           std::to_string(raw_bit_depth_) + "-bit sensor mode)");
  } else {
    raw_info_ = {};
  }
  LOG_INFO("Camera",
           "Camera " + std::to_string(camera_id) + " configured: format=" +
               stream_cfg.pixelFormat.toString() + " " +
               std::to_string(stream_cfg.size.width) + "x" +
               std::to_string(stream_cfg.size.height) + " stride=" +
               std::to_string(stream_cfg.stride));

  // Log the sensor's hardware FrameDurationLimits so callers can see what
  // FPS range libcamera advertises for this camera in isolation.
  auto [hw_min, hw_max] = getFrameDurationLimitsHw();
  if (hw_min > 0 || hw_max > 0) {
    double max_fps = hw_min > 0 ? (1e6 / hw_min) : 0.0;
    double min_fps = hw_max > 0 ? (1e6 / hw_max) : 0.0;
    LOG_INFO("Camera",
             "Camera " + std::to_string(camera_id) +
                 " HW FrameDurationLimits: min=" + std::to_string(hw_min) +
                 " µs (" + std::to_string(max_fps).substr(0, 5) +
                 " fps max), max=" + std::to_string(hw_max) + " µs (" +
                 std::to_string(min_fps).substr(0, 4) + " fps min)");
    LOG_INFO("Camera",
             "NOTE: HW limits reflect the underlying IMX519 sensor spec. "
             "Multi-sensor boards (e.g. Arducam quad-kit) consolidate "
             "physical sensors into one logical camera and may achieve "
             "lower fps than advertised due to internal driver overhead.");
  }

  // Log the sensor's hardware LensPosition range (dioptres) if it has a
  // focuser, so callers can see the AF range libcamera advertises.
  LensPositionLimits lens_limits = getLensPositionLimitsHw();
  if (!std::isnan(lens_limits.min) || !std::isnan(lens_limits.max)) {
    LOG_INFO("Camera",
             "Camera " + std::to_string(camera_id) +
                 " HW LensPosition range: min=" +
                 std::to_string(lens_limits.min) + " dpt, max=" +
                 std::to_string(lens_limits.max) + " dpt, default=" +
                 std::to_string(lens_limits.def) + " dpt");
  }
  return true;
}

bool Camera::start() {
  if (state != CameraState::CONFIGURED) {
    LOG_ERROR("Camera",
              "Camera " + std::to_string(camera_id) + " is not configured");
    return false;
  }

  lcam->requestCompleted.connect(this, &Camera::onRequestComplete);

  libcamera::ControlList controls(lcam->controls());
  controls.set(libcamera::controls::AwbMode,
               static_cast<int32_t>(libcamera::controls::AwbModeAuto));
  if (af_continuous_.load()) {
    controls.set(libcamera::controls::AfMode,
                 static_cast<int32_t>(libcamera::controls::AfModeContinuous));
  } else {
    controls.set(libcamera::controls::AfMode,
                 static_cast<int32_t>(libcamera::controls::AfModeManual));
    controls.set(libcamera::controls::LensPosition, lens_position_.load());
  }
  applied_focus_generation_ = focus_generation_.load();

  if (ae_auto_.load()) {
    controls.set(libcamera::controls::ExposureTimeMode,
                 static_cast<int32_t>(libcamera::controls::ExposureTimeModeAuto));
  } else {
    controls.set(libcamera::controls::ExposureTimeMode,
                 static_cast<int32_t>(libcamera::controls::ExposureTimeModeManual));
    controls.set(libcamera::controls::ExposureTime, exposure_time_us_.load());
  }
  applied_exposure_generation_ = exposure_generation_.load();

  int64_t fd_initial = frame_duration_us_.load();
  if (fd_initial > 0) {
    int64_t v[2] = {fd_initial, fd_initial};
    controls.set(libcamera::controls::FrameDurationLimits,
                 FrameDurationSpan(v));
    LOG_INFO("Camera",
             "Camera " + std::to_string(camera_id) +
                 " start: applying FrameDurationLimits lock @ " +
                 std::to_string(fd_initial) + " µs (" +
                 std::to_string(1e6 / fd_initial).substr(0, 5) + " fps)");
  } else {
    LOG_INFO("Camera",
             "Camera " + std::to_string(camera_id) +
                 " start: no FrameDurationLimits applied (libcamera default)");
  }
  applied_frame_duration_generation_ = frame_duration_generation_.load();

  // A stack never outlives a capture session (stop_cameras cancels it), so
  // start from the preview settings alone.
  override_active_.store(false);
  applied_override_generation_ = override_generation_.load();

  // Arm the capture watchdog before the first request goes out, so a camera
  // that never delivers a single frame is still reported as stalled.
  last_frame_wall_us_.store(nowMonotonicUs());
  observed_interval_us_.store(0);
  capture_failed_.store(false);

  should_stop = false;
  if (lcam->start(&controls) < 0) {
    LOG_ERROR("Camera",
              "Failed to start camera " + std::to_string(camera_id));
    lcam->requestCompleted.disconnect(this);
    return false;
  }

  for (auto& req : requests) {
    req->reuse(libcamera::Request::ReuseBuffers);
    if (lcam->queueRequest(req.get()) < 0) {
      LOG_ERROR("Camera", "Failed to queue initial request for camera " +
                              std::to_string(camera_id));
      lcam->stop();
      lcam->requestCompleted.disconnect(this);
      return false;
    }
  }

  state = CameraState::RUNNING;
  LOG_INFO("Camera",
           "Camera " + std::to_string(camera_id) + " started successfully");
  return true;
}

bool Camera::stop() {
  if (state != CameraState::RUNNING) {
    return true;
  }

  LOG_INFO("Camera", "Stopping camera " + std::to_string(camera_id));
  should_stop = true;
  new_frame_cv.notify_all();

  lcam->stop();
  lcam->requestCompleted.disconnect(this);

  // Drop the published frame so a streamer that subscribes after the stop
  // (an observer waiting for the next start_cameras, say) never receives a
  // stale pre-stop frame. The sequence number is left alone on purpose.
  {
    std::lock_guard<std::mutex> lock(latest_frame_mutex);
    latest_frame_.reset();
  }

  state = CameraState::CONFIGURED;
  LOG_INFO("Camera", "Camera " + std::to_string(camera_id) + " stopped");
  return true;
}

bool Camera::unconfigure() {
  if (state == CameraState::RUNNING) {
    LOG_ERROR("Camera", "Camera " + std::to_string(camera_id) +
                            ": unconfigure rejected while RUNNING");
    return false;
  }
  if (state == CameraState::IDLE) {
    return true;  // already there
  }
  LOG_INFO("Camera",
           "Unconfiguring camera " + std::to_string(camera_id));
  releaseConfiguredResources();
  state = CameraState::IDLE;
  return true;
}

focus_region::Region Camera::getFocusFomRegion() const {
  return focus_region::fomRegion(sensor_mode_.width, sensor_mode_.height,
                                 config.outWidth(), config.outHeight());
}

bool Camera::mapBuffer(libcamera::FrameBuffer* buf,
                       std::vector<MappedPlane>& planes,
                       std::vector<MmapRegion>& regions) {
  planes.resize(buf->planes().size());

  // Determine total mapped size required for each unique fd.
  // mmap requires page-aligned offsets, so we map each fd from offset 0
  // with enough length to cover all planes that share it, then derive
  // per-plane pointers as base + plane.offset.
  std::map<int, size_t> fd_total_size;
  for (const auto& plane : buf->planes()) {
    int fd = plane.fd.get();
    size_t needed = static_cast<size_t>(plane.offset) + plane.length;
    fd_total_size[fd] = std::max(fd_total_size[fd], needed);
  }

  std::map<int, void*> fd_base;
  for (auto& [fd, total] : fd_total_size) {
    void* base = ::mmap(nullptr, total, PROT_READ, MAP_SHARED, fd, 0);
    if (base == MAP_FAILED) {
      LOG_ERROR("Camera", "mmap failed for camera " + std::to_string(camera_id));
      return false;  // regions already pushed are unmapped by the caller
    }
    fd_base[fd] = base;
    regions.push_back({base, total});
  }

  for (size_t p = 0; p < buf->planes().size(); ++p) {
    const libcamera::FrameBuffer::Plane& plane = buf->planes()[p];
    uint8_t* ptr = static_cast<uint8_t*>(fd_base[plane.fd.get()]) + plane.offset;
    planes[p] = {ptr, plane.length};
  }
  return true;
}

void Camera::releaseConfiguredResources() {
  for (auto& regions : mmap_regions) {
    for (auto& r : regions) {
      if (r.base != MAP_FAILED) {
        ::munmap(r.base, r.size);
        r.base = MAP_FAILED;
      }
    }
  }
  mmap_regions.clear();
  mapped_planes.clear();
  raw_mapped_planes_.clear();
  requests.clear();
  if (allocator && cam_config) {
    allocator->free(cam_config->at(0).stream());
    if (raw_stream_) allocator->free(raw_stream_);
  }
  raw_stream_ = nullptr;
  allocator.reset();
  cam_config.reset();
  if (lcam_acquired_) {
    lcam->release();
    lcam_acquired_ = false;
  }
}

void Camera::onRequestComplete(libcamera::Request* request) {
  if (should_stop) return;
  if (request->status() == libcamera::Request::RequestCancelled) return;

  uint64_t slot = request->cookie();
  libcamera::Stream* stream = cam_config->at(0).stream();
  const libcamera::StreamConfiguration& stream_cfg = cam_config->at(0);

  libcamera::FrameBuffer* buf = request->findBuffer(stream);
  if (!buf) {
    LOG_WARN("Camera", "Camera " + std::to_string(camera_id) +
                           " requestCompleted: no buffer found");
    goto requeue;
  }

  {
    // Extract hardware timestamp and actual frame duration from libcamera
    // metadata. These reflect the real ISP-level cadence rather than the
    // sensor's theoretical limits, so they expose any multi-camera ISP
    // bandwidth sharing overhead.
    uint64_t hw_ts_ns = buf->metadata().timestamp;  // nanoseconds
    uint64_t hw_ts_us = hw_ts_ns / 1000;            // microseconds

    int64_t actual_fd_us = 0;
    auto fd_meta = request->metadata().get(libcamera::controls::FrameDuration);
    if (fd_meta) actual_fd_us = *fd_meta;

    // Per-frame focus metadata reported by the IPA for this exact frame.
    // Present in manual, auto and continuous AF; absent on focuser-less
    // modules. lens_position is in dioptres (0 = infinity).
    float lens_position = std::numeric_limits<float>::quiet_NaN();
    auto lp_meta = request->metadata().get(libcamera::controls::LensPosition);
    if (lp_meta) lens_position = *lp_meta;

    uint8_t af_state = 0xFF;
    auto afs_meta = request->metadata().get(libcamera::controls::AfState);
    if (afs_meta) af_state = static_cast<uint8_t>(*afs_meta);

    // Contrast figure of merit the RPi IPA computes from the frontend's focus
    // statistics, averaged over a fixed central block (focus_region.hpp).
    int32_t focus_fom = -1;
    auto fom_meta = request->metadata().get(libcamera::controls::FocusFoM);
    if (fom_meta) focus_fom = *fom_meta;

    // When the frame was exposed: the sensor's frame start (end of the first
    // row's exposure, same CLOCK_MONOTONIC as hw_ts_ns) and the exposure time
    // the IPA applied. hw_ts_ns itself is the buffer's completion, ~2 frame
    // times later on the Pi (readout + ISP).
    uint64_t sensor_ts_us = 0;
    auto st_meta = request->metadata().get(libcamera::controls::SensorTimestamp);
    if (st_meta && *st_meta > 0) sensor_ts_us = static_cast<uint64_t>(*st_meta) / 1000;
    uint32_t exposure_us = 0;
    auto et_meta = request->metadata().get(libcamera::controls::ExposureTime);
    if (et_meta && *et_meta > 0) exposure_us = static_cast<uint32_t>(*et_meta);

    // Feed the capture watchdog: wall-clock arrival time plus an EMA of the
    // interval between arrivals. Done before the (potentially slow) frame copy
    // and callback below so a slow consumer doesn't look like a dead sensor.
    {
      const uint64_t now_us = nowMonotonicUs();
      const uint64_t prev_us = last_frame_wall_us_.exchange(now_us);
      // A frame arrived, so any stall is over. Clearing the latch means each
      // stall *episode* is reported once: a permanent frontend timeout yields
      // exactly one report (no frame ever clears it), while a transient stall
      // that recovers can be reported again if it happens later.
      capture_failed_.store(false);
      if (prev_us > 0 && now_us > prev_us) {
        const uint64_t interval = now_us - prev_us;
        const uint64_t ema = observed_interval_us_.load();
        observed_interval_us_.store(ema == 0 ? interval
                                            : (ema * 3 + interval) / 4);
      }
    }

    // Periodic FPS diagnostics at INFO level (every 30 frames per camera).
    if (last_frame_ts_ns_ > 0) {
      uint64_t interval_ns = hw_ts_ns - last_frame_ts_ns_;
      ++fps_log_counter_;
      if (fps_log_counter_ >= 30) {
        double actual_fps = 1e9 / static_cast<double>(interval_ns);
        LOG_INFO("Camera",
                 "Camera " + std::to_string(camera_id) +
                     " frame#" + std::to_string(frame_counter) +
                     " hw_interval=" + std::to_string(interval_ns / 1000) +
                     " µs  actual_fps=" +
                     std::to_string(actual_fps).substr(0, 5) +
                     "  IPA_frame_duration=" + std::to_string(actual_fd_us) +
                     " µs");
        fps_log_counter_ = 0;
      }
    }
    last_frame_ts_ns_ = hw_ts_ns;

    LOG_DEBUG("Camera",
              "Camera " + std::to_string(camera_id) +
                  " frame#" + std::to_string(frame_counter) +
                  " ts=" + std::to_string(hw_ts_us) +
                  " µs  IPA_fd=" + std::to_string(actual_fd_us) + " µs");

    // Hand the raw twin of this frame to the stacker, read in place from its
    // DMA buffer. The buffer goes back to libcamera at requeue, so the
    // callback must be done with it by the time it returns.
    if (onRawFrame && !raw_mapped_planes_.empty() && raw_stream_) {
      libcamera::FrameBuffer* raw_buf = request->findBuffer(raw_stream_);
      if (raw_buf && slot < raw_mapped_planes_.size() &&
          !raw_mapped_planes_[slot].empty() &&
          raw_mapped_planes_[slot][0].data != MAP_FAILED) {
        const libcamera::StreamConfiguration& raw_cfg = cam_config->at(1);
        RawFrame raw;
        raw.data = static_cast<const uint8_t*>(raw_mapped_planes_[slot][0].data);
        raw.stride = raw_cfg.stride;
        raw.width = raw_cfg.size.width;
        raw.height = raw_cfg.size.height;
        raw.bit_depth = raw_bit_depth_;
        raw.camera_id = camera_id;
        raw.frame_id = frame_counter.load();
        raw.timestamp_us = hw_ts_us;
        raw.frame_duration_us = static_cast<uint32_t>(actual_fd_us > 0 ? actual_fd_us : 0);
        const auto& md = request->metadata();
        if (auto v = md.get(libcamera::controls::ExposureTime)) raw.exposure_time_us = *v;
        if (auto v = md.get(libcamera::controls::AnalogueGain)) raw.analogue_gain = *v;
        if (auto v = md.get(libcamera::controls::SensorBlackLevels)) {
          float sum = 0.f;
          for (int32_t b : *v) sum += static_cast<float>(b);
          if (!v->empty()) raw.black_level = sum / static_cast<float>(v->size());
        }
        raw.lens_position = lens_position;
        raw.af_state = af_state;
        raw.focus_fom = focus_fom;
        // The buffer may be CPU-cached: bracket the read with the dma-buf
        // sync calls so the CPU sees what the frontend wrote, not stale
        // cache lines from an earlier frame in the same buffer.
        const int fd = raw_buf->planes()[0].fd.get();
        struct dma_buf_sync sync{DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ};
        ::ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
        onRawFrame(raw);
        sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
        ::ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
      }
    }

    // Nothing consumes live frames (see setLiveFrames): skip the copy of a
    // whole YUV frame per capture, and the memory it would hold.
    if (!live_frames_.load()) {
      ++frame_counter;
      goto requeue;
    }

    // Built shared from the start, so the copy out of the DMA buffer is the
    // only one made on this thread: the callback (the detector's pending slot)
    // and every streamer hold this same allocation. This is libcamera's own
    // thread, and at 4056x3040 each extra copy is 18.7 MB of fresh memory to
    // fault in — under memory pressure that blocks in reclaim, and a callback
    // that overruns the dequeue timeout kills the frontend for good (see
    // CLAUDE.md, Resource Guards).
    auto frame = std::make_shared<FrameData>();
    frame->camera_id = camera_id;
    frame->frame_id = frame_counter++;
    frame->width = stream_cfg.size.width;
    frame->height = stream_cfg.size.height;
    frame->bytes_per_line = stream_cfg.stride;
    frame->pixel_format = stream_cfg.pixelFormat.fourcc();
    frame->timestamp_us = hw_ts_us;
    frame->frame_duration_us = static_cast<uint32_t>(actual_fd_us > 0 ? actual_fd_us : 0);
    frame->lens_position = lens_position;
    frame->af_state = af_state;
    frame->focus_fom = focus_fom;
    frame->sensor_timestamp_us = sensor_ts_us;
    frame->exposure_time_us = exposure_us;

    size_t total = 0;
    for (const auto& plane : buf->planes()) total += plane.length;
    frame->data.resize(total);

    size_t offset = 0;
    for (size_t p = 0; p < buf->planes().size(); ++p) {
      size_t len = buf->planes()[p].length;
      if (slot < mapped_planes.size() && p < mapped_planes[slot].size() &&
          mapped_planes[slot][p].data != MAP_FAILED) {
        std::memcpy(frame->data.data() + offset,
                    mapped_planes[slot][p].data, len);
      }
      offset += len;
    }

    std::shared_ptr<const FrameData> published = std::move(frame);
    // The captured-frame callback (trigger capturer, then saveFrame) runs
    // before the frame is published for streaming.
    if (onFrameCaptured) onFrameCaptured(published);
    {
      std::lock_guard<std::mutex> lock(latest_frame_mutex);
      latest_frame_ = std::move(published);
      ++latest_seq_;
    }
    new_frame_cv.notify_one();
    if (onFrameAvailable) onFrameAvailable();
  }

requeue:
  if (!should_stop) {
    request->reuse(libcamera::Request::ReuseBuffers);
    uint64_t gen = focus_generation_.load();
    if (gen != applied_focus_generation_) {
      libcamera::ControlList& reqctrls = request->controls();
      if (af_continuous_.load()) {
        reqctrls.set(
            libcamera::controls::AfMode,
            static_cast<int32_t>(libcamera::controls::AfModeContinuous));
      } else {
        reqctrls.set(libcamera::controls::AfMode,
                     static_cast<int32_t>(libcamera::controls::AfModeManual));
        reqctrls.set(libcamera::controls::LensPosition, lens_position_.load());
      }
      applied_focus_generation_ = gen;
    }
    // A stack's pinned exposure/gain, or the return to the preview ones.
    // Ahead of the preview exposure below so that, on release, the preview
    // exposure is re-sent in this same request.
    uint64_t ov_gen = override_generation_.load();
    if (ov_gen != applied_override_generation_) {
      libcamera::ControlList& reqctrls = request->controls();
      if (override_active_.load()) {
        const int32_t exp = override_exposure_us_.load();
        if (exp > 0) {
          reqctrls.set(libcamera::controls::ExposureTimeMode,
                       static_cast<int32_t>(libcamera::controls::ExposureTimeModeManual));
          reqctrls.set(libcamera::controls::ExposureTime, exp);
        }
        const float gain = override_gain_.load();
        if (gain > 0.f) {
          reqctrls.set(libcamera::controls::AnalogueGainMode,
                       static_cast<int32_t>(libcamera::controls::AnalogueGainModeManual));
          reqctrls.set(libcamera::controls::AnalogueGain, gain);
        }
      } else {
        // The preview never pins gain, so releasing means handing it back
        // to the AGC; forcing a mismatch re-sends the preview exposure.
        reqctrls.set(libcamera::controls::AnalogueGainMode,
                     static_cast<int32_t>(libcamera::controls::AnalogueGainModeAuto));
        applied_exposure_generation_ = ~exposure_generation_.load();
      }
      applied_override_generation_ = ov_gen;
    }
    uint64_t exp_gen = exposure_generation_.load();
    // While a stack pins the exposure, a preview change waits for release.
    if (exp_gen != applied_exposure_generation_ && !override_active_.load()) {
      libcamera::ControlList& reqctrls = request->controls();
      if (ae_auto_.load()) {
        reqctrls.set(libcamera::controls::ExposureTimeMode,
                     static_cast<int32_t>(libcamera::controls::ExposureTimeModeAuto));
      } else {
        reqctrls.set(libcamera::controls::ExposureTimeMode,
                     static_cast<int32_t>(libcamera::controls::ExposureTimeModeManual));
        reqctrls.set(libcamera::controls::ExposureTime, exposure_time_us_.load());
      }
      applied_exposure_generation_ = exp_gen;
    }
    uint64_t fd_gen = frame_duration_generation_.load();
    if (fd_gen != applied_frame_duration_generation_) {
      libcamera::ControlList& reqctrls = request->controls();
      int64_t fd = frame_duration_us_.load();
      if (fd > 0) {
        int64_t v[2] = {fd, fd};
        reqctrls.set(libcamera::controls::FrameDurationLimits,
                     FrameDurationSpan(v));
      } else {
        // Runtime "unset": release the lock by applying the HW max range
        // (omitting the control would just leave the previous lock in place).
        auto [hw_min, hw_max] = getFrameDurationLimitsHw();
        if (hw_max > 0) {
          int64_t v[2] = {hw_min, hw_max};
          reqctrls.set(libcamera::controls::FrameDurationLimits,
                       FrameDurationSpan(v));
        }
      }
      applied_frame_duration_generation_ = fd_gen;
    }
    lcam->queueRequest(request);
  }
}

void Camera::setLensPosition(float lens_position) {
  if (lens_position < 0.0f) {
    af_continuous_.store(true);
    LOG_INFO("Camera", "Camera " + std::to_string(camera_id) +
                           " setLensPosition: continuous AF");
  } else {
    lens_position_.store(lens_position);
    af_continuous_.store(false);
    LOG_INFO("Camera", "Camera " + std::to_string(camera_id) +
                           " setLensPosition: manual @ " +
                           std::to_string(lens_position) + " dioptres");
  }
  focus_generation_.fetch_add(1);
}

void Camera::setExposureTime(int32_t exposure_time_us) {
  if (exposure_time_us < 0) {
    ae_auto_.store(true);
    LOG_INFO("Camera", "Camera " + std::to_string(camera_id) +
                           " setExposureTime: auto AE");
  } else {
    exposure_time_us_.store(exposure_time_us);
    ae_auto_.store(false);
    LOG_INFO("Camera", "Camera " + std::to_string(camera_id) +
                           " setExposureTime: manual @ " +
                           std::to_string(exposure_time_us) + " \xc2\xb5s");
  }
  exposure_generation_.fetch_add(1);
}

void Camera::setCaptureOverride(std::optional<int32_t> exposure_time_us,
                                std::optional<float> analogue_gain) {
  override_exposure_us_.store(exposure_time_us.value_or(0));
  override_gain_.store(analogue_gain.value_or(0.f));
  override_active_.store(true);
  override_generation_.fetch_add(1);
}

void Camera::clearCaptureOverride() {
  if (!override_active_.exchange(false)) return;
  override_generation_.fetch_add(1);
}

void Camera::setFrameDuration(int64_t frame_duration_us) {
  if (frame_duration_us <= 0) {
    frame_duration_us_.store(0);
    LOG_INFO("Camera", "Camera " + std::to_string(camera_id) +
                           " setFrameDuration: unset");
  } else {
    frame_duration_us_.store(frame_duration_us);
    LOG_INFO("Camera", "Camera " + std::to_string(camera_id) +
                           " setFrameDuration: locked @ " +
                           std::to_string(frame_duration_us) + " \xc2\xb5s");
  }
  frame_duration_generation_.fetch_add(1);
}

std::pair<int64_t, int64_t> Camera::getFrameDurationLimitsHw() const {
  if (!lcam_acquired_) return {0, 0};
  const auto& cmap = lcam->controls();
  auto it = cmap.find(&libcamera::controls::FrameDurationLimits);
  if (it == cmap.end()) return {0, 0};
  // The Raspberry Pi pipeline handler registers FrameDurationLimits with
  // scalar int64_t min/max bounds (despite the control type being
  // a span of two int64_t).
  const libcamera::ControlInfo& info = it->second;
  return {info.min().get<int64_t>(), info.max().get<int64_t>()};
}

LensPositionLimits Camera::getLensPositionLimitsHw() const {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  if (!lcam_acquired_) return {nan, nan, nan};
  const auto& cmap = lcam->controls();
  auto it = cmap.find(&libcamera::controls::LensPosition);
  if (it == cmap.end()) return {nan, nan, nan};  // fixed-focus module
  // LensPosition is a float control (dioptres). def() may be unset on some
  // pipelines; fall back to NaN rather than reading an empty ControlValue.
  const libcamera::ControlInfo& info = it->second;
  float def = info.def().isNone() ? nan : info.def().get<float>();
  return {info.min().get<float>(), info.max().get<float>(), def};
}

std::pair<float, float> Camera::getAnalogueGainLimitsHw() const {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  if (!lcam_acquired_) return {nan, nan};
  const auto& cmap = lcam->controls();
  auto it = cmap.find(&libcamera::controls::AnalogueGain);
  if (it == cmap.end()) return {nan, nan};
  const libcamera::ControlInfo& info = it->second;
  return {info.min().get<float>(), info.max().get<float>()};
}

void Camera::setLiveFrames(bool enabled) {
  if (live_frames_.exchange(enabled) && !enabled) {
    std::lock_guard<std::mutex> lock(latest_frame_mutex);
    latest_frame_.reset();
  }
}

bool Camera::getFrameForStreaming(uint64_t& last_seen_seq,
                                  std::shared_ptr<const FrameData>& frame) {
  std::lock_guard<std::mutex> lock(latest_frame_mutex);
  if (!latest_frame_ || latest_seq_ <= last_seen_seq) return false;
  frame = latest_frame_;
  last_seen_seq = latest_seq_;
  return true;
}

bool Camera::waitForNewFrame(uint64_t last_seen_seq,
                             std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(latest_frame_mutex);
  return new_frame_cv.wait_for(lock, timeout, [this, last_seen_seq] {
    return (latest_frame_ && latest_seq_ > last_seen_seq) ||
           should_stop.load();
  });
}

void Camera::setFrameAvailableCallback(std::function<void()> callback) {
  onFrameAvailable = callback;
}

uint64_t Camera::captureStalledForUs() const {
  if (state != CameraState::RUNNING) return 0;
  const uint64_t last = last_frame_wall_us_.load();
  if (last == 0) return 0;  // not started
  const uint64_t now = nowMonotonicUs();
  if (now <= last) return 0;
  const uint64_t elapsed = now - last;

  // Expected cadence: the slowest of what we are seeing, what was asked for,
  // and what a manual shutter alone forces (frame duration can never be
  // shorter than the exposure). Taking the maximum matters because the EMA
  // lags a deliberate slow-down: switching 2 fps -> 0.1 fps would otherwise be
  // measured against the old 0.5 s cadence and reported as a stall, when in
  // fact the camera is doing exactly what it was told.
  uint64_t expected = observed_interval_us_.load();
  const int64_t requested = frame_duration_us_.load();
  if (requested > 0)
    expected = std::max(expected, static_cast<uint64_t>(requested));
  if (!ae_auto_.load()) {
    const int32_t shutter = exposure_time_us_.load();
    if (shutter > 0)
      expected = std::max(expected, static_cast<uint64_t>(shutter));
  }
  if (override_active_.load()) {
    const int32_t shutter = override_exposure_us_.load();
    if (shutter > 0)
      expected = std::max(expected, static_cast<uint64_t>(shutter));
  }
  // Nothing known yet (auto cadence, no frame delivered): assume 1 s.
  if (expected == 0) expected = 1000000;
  // 10x the cadence, never under 3 s. libcamera's own frontend watchdog is 5x
  // the frame duration floored at 1 s, so this always trips afterwards: when
  // we report a stall, the frontend really is gone rather than merely late.
  const uint64_t limit = std::max<uint64_t>(expected * 10, 3000000);
  return elapsed > limit ? elapsed : 0;
}

bool Camera::markCaptureFailed() {
  if (capture_failed_.exchange(true)) return false;
  // Deliberately NOT a lifecycle state change. Moving to CameraState::ERROR
  // here would wedge the documented recovery: stop() early-returns unless the
  // camera is RUNNING (so libcamera would be left started with
  // requestCompleted still connected, and unconfigure() would then free
  // buffers underneath it), and start() refuses anything but CONFIGURED. The
  // latch above is all the once-only reporting needs.
  LOG_ERROR("Camera", "Camera " + std::to_string(camera_id) +
                          ": capture has stopped delivering frames");
  return true;
}
