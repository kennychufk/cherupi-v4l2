#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

// Logging levels
enum class LogLevel { ERROR = 0, WARN = 1, INFO = 2, DEBUG = 3 };

// Global logger class
class Logger {
 private:
  static LogLevel current_level;
  static std::mutex log_mutex;

  static std::string getLevelString(LogLevel level) {
    switch (level) {
      case LogLevel::ERROR:
        return "ERROR";
      case LogLevel::WARN:
        return "WARN ";
      case LogLevel::INFO:
        return "INFO ";
      case LogLevel::DEBUG:
        return "DEBUG";
      default:
        return "UNKNOWN";
    }
  }

  static std::string getTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  now.time_since_epoch()) %
              1000;

    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    ss << '.' << std::setfill('0') << std::setw(3) << ms.count();
    return ss.str();
  }

 public:
  static void setLevel(LogLevel level) { current_level = level; }
  static LogLevel getLevel() { return current_level; }

  static void log(LogLevel level, const std::string& component,
                  const std::string& message) {
    if (level > current_level) return;

    std::lock_guard<std::mutex> lock(log_mutex);
    auto& stream = (level == LogLevel::ERROR) ? std::cerr : std::cout;
    stream << "[" << getTimestamp() << "] [" << getLevelString(level) << "] ["
           << component << "] " << message << std::endl;
  }
};

// Convenience macros for logging
#define LOG_ERROR(component, msg) Logger::log(LogLevel::ERROR, component, msg)
#define LOG_WARN(component, msg) Logger::log(LogLevel::WARN, component, msg)
#define LOG_INFO(component, msg) Logger::log(LogLevel::INFO, component, msg)
#define LOG_DEBUG(component, msg) Logger::log(LogLevel::DEBUG, component, msg)

// Chunked transfer structures
struct ChunkStartMarker {
  uint32_t magic = 0x4348554E;  // 'CHUN' in hex
  uint32_t version = 9;
} __attribute__((packed));

struct ChunkHeader {
  uint32_t frame_uuid;
  uint32_t frame_id;
  uint32_t camera_id;
  uint32_t total_chunks;
  uint32_t total_size;
  uint32_t bytes_per_line;
  uint32_t width;
  uint32_t height;
  uint32_t pixel_format;  // FourCC (e.g. YUV420 = V4L2_PIX_FMT_YUV420)
  uint32_t frames_saved;
  // v3 additions: hardware-level frame timing from libcamera metadata.
  // timestamp_us: monotonic hardware capture timestamp in µs (from
  //   FrameMetadata::timestamp / 1000). Clients can diff consecutive
  //   timestamps to compute actual inter-frame intervals (real FPS).
  // frame_duration_us: actual frame duration reported by the ISP/IPA for this
  //   frame (libcamera FrameDuration metadata, µs). Reflects real per-frame
  //   cadence including any ISP scheduling overhead (e.g. multi-camera sharing).
  //   0 if the metadata was not available.
  uint64_t timestamp_us;
  uint32_t frame_duration_us;
  // v4 additions: variable-size detection block. When the save mode is a
  // detector mode (`checkerboard`/`checkerboard2x2` from v4, `aruco`/`aruco2x2`
  // from v6) and detection found at least one board/marker, the same WS message
  // that carries this ChunkHeader also carries the block immediately after.
  // `num_corner_sets` counts the records in the block (one per detected board,
  // or one per detected ArUco marker); `corner_block_size` is its total byte
  // length. The per-record layout depends on `detection_kind` (see below):
  // `CornerSetHeader` records for checkerboard, `MarkerSetHeader` records for
  // aruco. Coordinates are in full-frame Y-plane pixels regardless of the
  // saver's `*_full_res_detection` setting or 2x2 quadrant split. Both fields
  // are 0 when no block follows.
  uint32_t corner_block_size;
  uint16_t num_corner_sets;
  // v8: the trigger_id / stack_id (low 16 bits) of the trigger_capture or
  // stack_capture that produced this frame; 0 on a live frame. Was
  // `reserved` (always 0) before v8.
  uint16_t capture_id;
  // v5 additions: per-frame focus metadata reported by the libcamera IPA for
  // this exact frame (EXIF-style), valid in manual, auto and continuous AF.
  // lens_position: focus distance the IPA actually applied, in dioptres
  //   (reciprocal metres; 0 = infinity). NaN when libcamera reported no
  //   LensPosition for the frame (e.g. sensor module without a focuser).
  // af_state: libcamera AfState enum (0=Idle, 1=Scanning, 2=Focused,
  //   3=Failed). 0xFF when no AfState was reported for the frame.
  float lens_position;
  uint8_t af_state;
  // v6 addition: classifies the detection block that follows this header (and
  // therefore how to parse each of its `num_corner_sets` records). 0 = none
  // (no detector ran; no block), 1 = checkerboard (records are CornerSetHeader),
  // 2 = aruco (records are MarkerSetHeader). See DetectionKind. Carried in a
  // byte that was `reserved2[0]` (always 0) before v6, so ChunkHeader stays
  // 68 bytes.
  uint8_t detection_kind;
  // What the frame is (see FrameKind): 0 = a live camera frame, 1 = a
  // stacked raw image from `stack_capture`, 2 = a frame captured by
  // `trigger_capture`. Was `reserved2[0]` (always 0) before stacking existed.
  uint8_t frame_kind;
  uint8_t reserved2;
  // v7 addition: libcamera `FocusFoM` metadata for this frame — the Raspberry
  // Pi IPA's contrast figure of merit, averaged over a fixed central block of
  // its focus-statistics grid (see focus_region.hpp; the block is reported by
  // `configure` and `get_focus_fom_region`). Larger is sharper; only
  // comparable between frames of the same camera and scene. -1 when libcamera
  // reported no FocusFoM for the frame.
  int32_t focus_fom;
  // v9 additions: when the frame was exposed, on the same clock as
  // timestamp_us (CLOCK_MONOTONIC; `get_time`, §4.20).
  // sensor_timestamp_us: libcamera `SensorTimestamp` / 1000 — the sensor's
  //   frame start, i.e. the end of the first row's exposure and the start of
  //   its readout. timestamp_us is later: about where the frame leaves the ISP
  //   (~69 ms later for an IMX519 2328x1748 mode at 30 fps on a Pi 5).
  //   0 when not reported (and for a stacked image).
  // exposure_time_us: libcamera `ExposureTime` applied to this frame (µs);
  //   0 when not reported. The first row's mid-exposure is
  //   sensor_timestamp_us − exposure_time_us / 2.
  uint64_t sensor_timestamp_us;
  uint32_t exposure_time_us;
  uint32_t reserved3;
} __attribute__((packed));

// Classifies the detection block appended to a ChunkHeader (its `detection_kind`
// field) and, equivalently, which per-record header layout the block uses.
enum class DetectionKind : uint8_t {
  NONE = 0,          // no detector ran; no block follows
  CHECKERBOARD = 1,  // records are CornerSetHeader
  ARUCO = 2,         // records are MarkerSetHeader
};

// What a streamed frame is (its ChunkHeader `frame_kind`). Capture frames
// (STACK, TRIGGER) answer a request: they go to the commander that asked,
// once each, never superseded by a newer frame.
enum class FrameKind : uint8_t {
  LIVE = 0,     // a captured frame as the ISP delivered it (YUV420)
  STACK = 1,    // a stacked raw image (PIXEL_FORMAT_STACK_F32), see raw_stack.hpp
  TRIGGER = 2,  // the YUV420 frame a trigger_capture took
};

// FourCC of a stacked raw image: 'S','F','3','2' — single-channel float32,
// linear light, one sample per 2x2 Bayer quad (the quad's mean, black level
// subtracted, in the sensor's left-justified 16-bit DN), averaged over the
// stacked frames. No V4L2 format describes it, hence a private code.
constexpr uint32_t PIXEL_FORMAT_STACK_F32 =
    static_cast<uint32_t>('S') | (static_cast<uint32_t>('F') << 8) |
    (static_cast<uint32_t>('3') << 16) | (static_cast<uint32_t>('2') << 24);

// Per corner-set header inside a checkerboard CornerBlock (v4+;
// detection_kind == CHECKERBOARD). For `checkerboard` mode the single emitted
// set has set_id=0. For `checkerboard2x2`, one set is emitted per detecting
// quadrant with set_id = row*2 + col (0..3, where row and col are 0 for
// top/left and 1 for bottom/right).
struct CornerSetHeader {
  uint8_t set_id;
  // bit 0: coordinates are in full-frame Y-plane pixel space (always 1 in v4)
  uint8_t flags;
  uint16_t num_corners;  // = checkerboard_rows × checkerboard_cols
  // followed by num_corners × { float x; float y; }  (8 bytes each)
} __attribute__((packed));

// Per-marker header inside an aruco MarkerBlock (v6+; detection_kind == ARUCO).
// One record is emitted per detected ArUco/AprilTag marker. For `aruco` mode
// every record has quadrant=0 (whole frame); for `aruco2x2`, quadrant =
// row*2 + col (0..3) identifies the sub-frame the marker was detected in (the
// same marker may appear in more than one quadrant record). The 4 corners
// follow in the dictionary's canonical order (clockwise from the marker's
// top-left).
struct MarkerSetHeader {
  int32_t marker_id;  // ArUco/AprilTag dictionary id (DICT_APRILTAG_16h5)
  uint8_t quadrant;   // 0 (aruco) or row*2+col (aruco2x2, 0..3)
  // bit 0: coordinates are in full-frame Y-plane pixel space (always 1 in v6)
  uint8_t flags;
  uint16_t num_corners;  // = 4
  // followed by num_corners × { float x; float y; }  (8 bytes each)
} __attribute__((packed));

struct ChunkData {
  uint32_t magic = 0x43484E4B;  // 'CHNK' in hex
  uint32_t frame_uuid;
  uint32_t chunk_index;
  uint32_t chunk_size;
  // Actual data follows
} __attribute__((packed));

// Frame data structure for internal use
struct FrameData {
  std::vector<uint8_t> data;
  uint32_t frame_id = 0;
  uint32_t camera_id = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t bytes_per_line = 0;
  uint32_t pixel_format = 0;  // FourCC
  uint64_t timestamp_us = 0;      // hardware capture timestamp (µs)
  uint32_t frame_duration_us = 0; // actual frame duration from ISP metadata (µs)
  // Per-frame focus metadata from the libcamera IPA (see ChunkHeader v5).
  // NaN / 0xFF mean "not reported for this frame".
  float lens_position = std::numeric_limits<float>::quiet_NaN();  // dioptres
  uint8_t af_state = 0xFF;  // libcamera AfState enum, 0xFF = unavailable
  int32_t focus_fom = -1;   // libcamera FocusFoM (ChunkHeader v7), -1 = unavailable
  // libcamera SensorTimestamp (µs, frame start) and ExposureTime (µs) of this
  // frame (ChunkHeader v9); 0 = unavailable.
  uint64_t sensor_timestamp_us = 0;
  uint32_t exposure_time_us = 0;
  FrameKind frame_kind = FrameKind::LIVE;
  // trigger_id / stack_id of the capture that produced the frame; 0 = live.
  uint32_t capture_id = 0;

  // Rule of zero, deliberately. This used to hand-roll a copy constructor and
  // copy assignment that were byte-for-byte what the compiler generates — but
  // *declaring* them suppressed the implicit move operations, so every
  // `std::move(frame)` in the codebase silently deep-copied `data` instead.
  // At 4608x2592 YUV420 that is 17.9 MB per accidental copy, on the capture
  // thread. Letting the compiler generate all five keeps moves actually moving.
};

// Camera configuration
struct CameraConfig {
  // The sensor mode (must be one of the sensor's native modes).
  uint32_t width = 2328;
  uint32_t height = 1748;
  // The YUV420 stream's size, scaled from the sensor mode by the ISP; 0 =
  // the sensor mode's own size. A small output keeps the mode's field of
  // view at a fraction of the bytes (e.g. 256x192 from 2328x1748).
  uint32_t output_width = 0;
  uint32_t output_height = 0;
  // The YUV stream's colour space: "" = libcamera's default for the role,
  // or "sycc" (sRGB primaries + transfer, BT.601 full range: what a renderer's
  // sRGB output encodes to), "smpte170m", "rec709".
  std::string color_space;
  uint32_t outWidth() const { return output_width ? output_width : width; }
  uint32_t outHeight() const { return output_height ? output_height : height; }
  // Also capture the sensor's raw Bayer image, unpacked to 16 bits per sample
  // (no PISP_COMP1 compression), for `stack_capture`. The YUV420 main stream
  // is unaffected.
  bool raw = false;
};

// One raw Bayer frame as the camera hands it to the stacker: the mapped
// buffer of the unpacked 16-bit raw stream (each sample the sensor's N-bit
// value shifted left by 16 - N) plus the per-frame facts a stack checks and
// reports. Valid only for the duration of the callback.
struct RawFrame {
  const uint8_t* data = nullptr;
  size_t stride = 0;  // bytes per row
  uint32_t width = 0;
  uint32_t height = 0;
  unsigned bit_depth = 0;  // the sensor mode's own bit depth
  uint32_t camera_id = 0;
  uint32_t frame_id = 0;   // the frame_id the frame's YUV twin carries
  uint64_t timestamp_us = 0;
  uint32_t frame_duration_us = 0;
  int32_t exposure_time_us = -1;  // -1 = not reported
  float analogue_gain = std::numeric_limits<float>::quiet_NaN();
  // Mean of libcamera's SensorBlackLevels (already on the 16-bit scale); NaN
  // when not reported.
  float black_level = std::numeric_limits<float>::quiet_NaN();
  float lens_position = std::numeric_limits<float>::quiet_NaN();
  uint8_t af_state = 0xFF;
  int32_t focus_fom = -1;
};

// Per-frame processing modes. Each mode names the post-processing applied to
// a captured frame; whether processed frames are also written to disk is a
// separate axis controlled by ProcessConfig::save_frames. On-demand captures
// (trigger_capture, stack_capture) are not modes: they run in any of these,
// get the mode's detection and are never saved.
enum class ProcessMode {
  NONE,
  BUFFER,
  BATCH,
  CHECKERBOARD,
  CHECKERBOARD2X2,
  ARUCO,
  ARUCO2X2,
};

// Map a process mode to the DetectionKind its detector emits (NONE for the
// non-detector modes). Used to stamp ChunkHeader.detection_kind and to select
// the block serialization format.
inline DetectionKind detectionKindForMode(ProcessMode mode) {
  switch (mode) {
    case ProcessMode::CHECKERBOARD:
    case ProcessMode::CHECKERBOARD2X2:
      return DetectionKind::CHECKERBOARD;
    case ProcessMode::ARUCO:
    case ProcessMode::ARUCO2X2:
      return DetectionKind::ARUCO;
    default:
      return DetectionKind::NONE;
  }
}

// True for the four modes whose frames flow through the async best-effort
// detection worker (checkerboard/aruco, whole-frame or 2x2). These modes stream
// only detector-processed frames (carrying the detected corners/markers as a
// side-product) and, when `save_frames` is set, also write to disk only the
// frames that produced a detection.
inline bool isDetectorMode(ProcessMode mode) {
  return mode == ProcessMode::CHECKERBOARD || mode == ProcessMode::CHECKERBOARD2X2 ||
         mode == ProcessMode::ARUCO || mode == ProcessMode::ARUCO2X2;
}

// True for the modes that persist frames through the async writer pool (as
// opposed to BUFFER, which holds everything in RAM until stop). The pool is
// only actually started when `save_frames` is also set.
inline bool usesWriterPool(ProcessMode mode) {
  return mode == ProcessMode::BATCH || isDetectorMode(mode);
}

// Camera state
enum class CameraState { IDLE, CONFIGURED, RUNNING, ERROR };

// The two client roles a WebSocket connection can hold. The **commander** (the
// read-write client: the robot's vision component) owns the camera lifecycle
// and attributes; the **observer** (a read-only, CCTV-style telemetry view)
// can only receive frames. The server holds at most one connection of each.
enum class ClientRole { COMMANDER, OBSERVER };

inline const char* clientRoleName(ClientRole role) {
  return role == ClientRole::OBSERVER ? "observer" : "commander";
}

// Per-camera streaming options carried by `start_stream`. The defaults
// reproduce the pre-role behaviour: every eligible frame, full resolution.
struct StreamOptions {
  // Upper bound on the frames per second delivered for this camera; 0 means
  // uncapped. Enforced latest-wins: when the cap next allows a send, the
  // newest available frame is taken, so a capped stream never lags capture.
  double max_fps = 0.0;
  // Decimation factor (1, 2, 4 or 8) applied to the streamed YUV420 payload.
  // Each output pixel is the box average of a factor x factor block, so 2 cuts
  // the payload to a quarter. The frame header and any detection block are
  // expressed in the decimated frame's pixel space.
  uint32_t subsample = 1;
};

// Per-frame processing configuration.
struct ProcessConfig {
  ProcessMode mode = ProcessMode::NONE;

  // Whether processed frames are written to disk. Default true for backward
  // compatibility. Setting it false decouples detection from persistence: in a
  // detector mode (checkerboard/aruco, whole-frame or 2x2) the detector still
  // runs and still streams its side-products (corners/markers) to the client,
  // but no frames are written — the writer pool is not even started, and the
  // per-detection full-frame copy into the write queue is skipped. For the
  // pure-save modes (buffer/batch) false simply produces no output (there is no
  // side-product), so it is not a useful combination.
  bool save_frames = true;

  std::string output_dir = ".";
  bool prepend_timestamp_to_dir = false;
  size_t batch_size = 10;
  size_t writer_threads = 4;

  // Checkerboard detection parameters
  int checkerboard_rows = 8;
  int checkerboard_cols = 11;
  bool checkerboard_full_res_detection = false;
  int checkerboard_num_threads = 4;
  // Half-size (full-frame px) of the cv::cornerSubPix window that refines
  // every detected checkerboard corner on the full-resolution Y plane; 0
  // disables refinement. Shrunk per board to 40 % of the corner spacing. See
  // CheckerboardDetector::refine. 15 costs ~4 ms per board on a Pi 5 at
  // 4056x3040 (40: ~22 ms) against ~400 ms for the detection itself.
  int checkerboard_subpix_window = 15;

  // ArUco detection parameters (aruco / aruco2x2 modes). The dictionary is
  // hard-coded to DICT_APRILTAG_16h5. `aruco_full_res_detection` mirrors the
  // checkerboard flag (false ⇒ detect on the 2x-subsampled Y plane for speed).
  // `aruco_num_threads` bounds the aruco2x2 quadrant parallelism ([1, 4]).
  // `aruco_corner_refine` false ⇒ CORNER_REFINE_NONE (fastest, real-time),
  // true ⇒ CORNER_REFINE_SUBPIX (more precise corners, slower).
  // `aruco_edge_refine` (default ON) re-derives each marker's corners from
  // its edges in linear light after OpenCV's detection: OpenCV's corners —
  // NONE and SUBPIX alike — are taken AT the corner of a blurred square on
  // gamma-encoded luma, and sit ~1 px inside the true corner on a Camera
  // Module 3 Wide at 4608 px (every ~95 px tag read 2 % small). The fit
  // samples the middle of each edge instead, decodes the luma through
  // `aruco_edge_gamma` (2.2 = the ISP's output, as measured; 1.0 = none),
  // fits four lines and intersects them; a marker it cannot fit keeps
  // OpenCV's corners. See ArucoDetector.
  bool aruco_full_res_detection = false;
  int aruco_num_threads = 4;
  bool aruco_corner_refine = false;
  bool aruco_edge_refine = true;
  float aruco_edge_gamma = 2.2f;

  // Upper bound, in bytes, on the RAM held by the in-flight frame backlog:
  // BUFFER's `buffered_frames` plus the writer pool's `write_queue` and
  // `pending_batch`. 0 ⇒ derive one at start() from MemAvailable (see
  // capacity::defaultBacklogBudgetBytes).
  //
  // This bound is the difference between degrading and dying. Without it a
  // mode that retains or writes every frame grows unboundedly whenever it
  // outruns its sink, until the kernel OOM-kills the server mid-capture —
  // taking the frames it was collecting with it. On a 1 GB Pi 5 at 4608x2592
  // that is ~54 frames, i.e. under half a minute at 2 fps.
  //
  // On reaching the budget the processor keeps the earliest, contiguous run of
  // frames and refuses new ones, counting the drops (getFramesDroppedForBacklog)
  // and warning once. Frames already accepted are always flushed on stop.
  size_t backlog_max_bytes = 0;

  // Sustained write throughput of `output_dir`'s filesystem, in bytes/s, used
  // by the start_cameras feasibility check. 0 ⇒ measure it once with a short
  // O_DIRECT probe (see capacity::diskWriteBytesPerSecond). Set it explicitly
  // to skip the probe on a device whose throughput you already know.
  size_t disk_write_bytes_per_sec = 0;

  // Start capture even when the feasibility check says this mode cannot keep
  // up on this hardware. The check still runs and still logs, but start_cameras
  // no longer refuses — frames are dropped at the backlog budget instead.
  bool allow_overcommit = false;
};

// Message types for WebSocket protocol
namespace Protocol {
// Commands from client
constexpr const char* CMD_DISCOVER = "discover";
constexpr const char* CMD_GET_STATE = "get_state";
constexpr const char* CMD_CONFIGURE = "configure";
constexpr const char* CMD_UNCONFIGURE = "unconfigure";
constexpr const char* CMD_SET_PROCESS_MODE = "set_process_mode";
constexpr const char* CMD_TRIGGER_CAPTURE = "trigger_capture";
constexpr const char* CMD_START_CAMERAS = "start_cameras";
constexpr const char* CMD_START_STREAM = "start_stream";
constexpr const char* CMD_STOP_STREAM = "stop_stream";
constexpr const char* CMD_STOP_CAMERAS = "stop_cameras";
constexpr const char* CMD_RESET_FRAME_COUNTS = "reset_frame_counts";
constexpr const char* CMD_SET_HEADER_ONLY = "set_header_only";
constexpr const char* CMD_SET_LENS_POSITION = "set_lens_position";
constexpr const char* CMD_SET_EXPOSURE_TIME = "set_exposure_time";
constexpr const char* CMD_SET_FRAME_DURATION = "set_frame_duration";
constexpr const char* CMD_GET_FRAME_DURATION_LIMITS = "get_frame_duration_limits";
constexpr const char* CMD_GET_LENS_POSITION_LIMITS = "get_lens_position_limits";
constexpr const char* CMD_GET_FOCUS_FOM_REGION = "get_focus_fom_region";
constexpr const char* CMD_STACK_CAPTURE = "stack_capture";
constexpr const char* CMD_GET_TIME = "get_time";

// Response types from server
constexpr const char* TYPE_DISCOVERY = "discovery";
constexpr const char* TYPE_STATE = "state";
constexpr const char* TYPE_STATUS = "status";
constexpr const char* TYPE_FRAME = "frame";
constexpr const char* TYPE_ERROR = "error";
constexpr const char* TYPE_TRIGGER_RESULT = "trigger_result";
constexpr const char* TYPE_FRAME_DURATION_LIMITS = "frame_duration_limits";
constexpr const char* TYPE_LENS_POSITION_LIMITS = "lens_position_limits";
constexpr const char* TYPE_FOCUS_FOM_REGION = "focus_fom_region";
constexpr const char* TYPE_STACK_RESULT = "stack_result";
constexpr const char* TYPE_TIME = "time";

// `code` values carried by `error` responses that clients may want to branch
// on. Every other error is a plain message with no code.
constexpr const char* ERR_CODE_FORBIDDEN = "forbidden";
constexpr const char* ERR_CODE_CAPTURE_TIMEOUT = "capture_timeout";
}  // namespace Protocol

// Hardware LensPosition range from libcamera's ControlInfoMap, in dioptres
// (min ~0 = infinity, max = closest macro). `def` is the IPA's default lens
// position. Any field is NaN when the control is unavailable (no focuser, or
// cameras not acquired) — distinguishes "0 dioptres" (a valid value) from
// "unknown".
struct LensPositionLimits {
  float min;
  float max;
  float def;
};
