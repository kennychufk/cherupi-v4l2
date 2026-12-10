#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "frame_processor.hpp"
#include "frame_sink.hpp"
#include "stream_manager.hpp"
#include "types.hpp"

namespace {

namespace fs = std::filesystem;

// These two tests exercise the streaming path, not the writing path, but the
// detector modes they use still queue a write task per detection. Point that at
// the build tree's scratch directory: `output_dir = "."` made every run drop a
// stray cam<N>-<M>.yuv into whatever directory the test binary was invoked from
// (i.e. the repo root, via ctest).
std::string scratchOutputDir() {
  fs::path dir = fs::path(CHERUPI_TEST_SCRATCH_DIR) / "stream_chunking";
  std::error_code ec;
  fs::create_directories(dir, ec);
  return dir.string();
}

// Detection is async/best-effort, so poll the saver's detected-frame slot
// until the worker publishes a processed frame for `camera_id`. Returns false
// on timeout. On success `frame`/`sets` hold what the streamer would send.
bool waitForDetectedFrame(FrameProcessor& saver, uint32_t camera_id,
                          FrameData& frame, std::vector<CornerSet>& sets) {
  uint64_t cursor = 0;  // a fresh consumer
  std::shared_ptr<const FrameData> shared;
  for (int i = 0; i < 400; ++i) {
    if (saver.getDetectedFrameForStreaming(camera_id, cursor, shared, sets)) {
      frame = *shared;
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

// Captures each send() call as a separate message so tests can inspect the
// chunk stream independently of any transport.
class RecordingSink : public FrameSink {
 public:
  std::vector<std::vector<uint8_t>> messages;
  size_t buffered = 0;

  bool send(const uint8_t* data, size_t len) override {
    messages.emplace_back(data, data + len);
    return true;
  }
  size_t bufferedAmount() const override { return buffered; }
};

FrameData makeSyntheticFrame(size_t total_bytes, uint32_t cam_id = 0) {
  FrameData f;
  f.camera_id = cam_id;
  f.frame_id = 7;
  f.width = 1920;
  f.height = 1080;
  f.bytes_per_line = 1920;
  f.pixel_format = 0x32315559;  // 'YU12'
  f.focus_fom = 1234;
  f.sensor_timestamp_us = 987654321;
  f.exposure_time_us = 16500;
  f.data.resize(total_bytes);
  for (size_t i = 0; i < total_bytes; ++i) {
    f.data[i] = static_cast<uint8_t>(i & 0xFF);
  }
  return f;
}

TEST(StreamChunkingTest, ChunkedFrameProducesHeaderPlusChunkCount) {
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);

  RecordingSink sink;
  sm.setSink(&sink);

  const size_t payload = 1u << 20;  // 1 MiB
  FrameData frame = makeSyntheticFrame(payload);
  ASSERT_TRUE(sm.sendFrameForTest(frame, /*camera_id=*/0));

  const size_t expected_chunks =
      (payload + StreamManager::CHUNK_SIZE - 1) / StreamManager::CHUNK_SIZE;
  EXPECT_EQ(sink.messages.size(), 1 + expected_chunks);

  // Message 0: ChunkStartMarker + ChunkHeader. No corner block when the save
  // mode is NONE (the default for `dummy_saver`), so the message is exactly
  // marker + header bytes.
  ASSERT_EQ(sink.messages[0].size(),
            sizeof(ChunkStartMarker) + sizeof(ChunkHeader));

  ChunkStartMarker marker{};
  std::memcpy(&marker, sink.messages[0].data(), sizeof(marker));
  EXPECT_EQ(marker.magic, 0x4348554Eu);
  EXPECT_EQ(marker.version, 9u);

  ChunkHeader header{};
  std::memcpy(&header, sink.messages[0].data() + sizeof(marker),
              sizeof(header));
  EXPECT_EQ(header.total_chunks, expected_chunks);
  EXPECT_EQ(header.total_size, payload);
  EXPECT_EQ(header.width, 1920u);
  EXPECT_EQ(header.height, 1080u);
  EXPECT_EQ(header.corner_block_size, 0u);
  EXPECT_EQ(header.num_corner_sets, 0u);
  EXPECT_EQ(header.focus_fom, 1234);
  EXPECT_EQ(header.sensor_timestamp_us, 987654321u);
  EXPECT_EQ(header.exposure_time_us, 16500u);
  EXPECT_EQ(header.reserved3, 0u);

  // Subsequent messages are ChunkData packets.
  for (size_t i = 0; i < expected_chunks; ++i) {
    ChunkData cd{};
    ASSERT_GE(sink.messages[i + 1].size(), sizeof(ChunkData));
    std::memcpy(&cd, sink.messages[i + 1].data(), sizeof(cd));
    EXPECT_EQ(cd.magic, 0x43484E4Bu);
    EXPECT_EQ(cd.chunk_index, i);
    EXPECT_EQ(cd.frame_uuid, header.frame_uuid);

    size_t expected_size =
        std::min<size_t>(StreamManager::CHUNK_SIZE, payload - i * StreamManager::CHUNK_SIZE);
    EXPECT_EQ(cd.chunk_size, expected_size);
    EXPECT_EQ(sink.messages[i + 1].size(), sizeof(ChunkData) + expected_size);
  }

  sm.clearSink();
}

TEST(StreamChunkingTest, LastChunkCarriesRemainderBytes) {
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);

  RecordingSink sink;
  sm.setSink(&sink);

  // Pick a size that is not a multiple of CHUNK_SIZE.
  const size_t payload = StreamManager::CHUNK_SIZE * 3 + 123;
  FrameData frame = makeSyntheticFrame(payload);
  ASSERT_TRUE(sm.sendFrameForTest(frame, 0));

  ChunkData last{};
  std::memcpy(&last, sink.messages.back().data(), sizeof(last));
  EXPECT_EQ(last.chunk_size, 123u);
  EXPECT_EQ(sink.messages.back().size(), sizeof(ChunkData) + 123u);

  sm.clearSink();
}

TEST(StreamChunkingTest, HeaderOnlyModeSendsOnlyMarkerPlusHeader) {
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);

  RecordingSink sink;
  sm.setSink(&sink);
  sm.setHeaderOnlyMode(true);

  FrameData frame = makeSyntheticFrame(1u << 20);
  ASSERT_TRUE(sm.sendFrameForTest(frame, 0));

  ASSERT_EQ(sink.messages.size(), 1u);
  ASSERT_EQ(sink.messages[0].size(),
            sizeof(ChunkStartMarker) + sizeof(ChunkHeader));

  ChunkHeader header{};
  std::memcpy(&header,
              sink.messages[0].data() + sizeof(ChunkStartMarker),
              sizeof(header));
  EXPECT_EQ(header.total_chunks, 0u);
  EXPECT_EQ(header.total_size, 0u);
  // Geometry is still preserved in header-only mode.
  EXPECT_EQ(header.width, frame.width);
  EXPECT_EQ(header.height, frame.height);

  sm.clearSink();
}

TEST(StreamChunkingTest, ChunkHeaderEmitsZeroCornerBlockOnNoDetection) {
  // CHECKERBOARD2X2 over a uniform-gray frame: the detector runs and finds no
  // board, so it publishes the frame with an empty corner-set list, and the
  // streamer must encode that as num_corner_sets=0 with no bytes appended.
  CameraManager dummy_mgr;
  FrameProcessor saver;
  ProcessConfig cfg;
  cfg.mode = ProcessMode::CHECKERBOARD2X2;
  cfg.checkerboard_full_res_detection = true;
  cfg.checkerboard_num_threads = 4;
  cfg.writer_threads = 1;
  cfg.output_dir = scratchOutputDir();
  saver.configure(cfg);
  saver.start();

  FrameData detection_frame;
  detection_frame.camera_id = 2;
  detection_frame.frame_id = 99;
  detection_frame.width = 480;
  detection_frame.height = 360;
  detection_frame.bytes_per_line = 480;
  detection_frame.pixel_format = 0x32315559;
  detection_frame.data.assign(static_cast<size_t>(480) * 360 * 3 / 2, 128);
  saver.saveFrame(detection_frame);

  // The detector processes the frame (finding no board) and publishes it for
  // streaming with an empty corner set.
  FrameData det_frame;
  std::vector<CornerSet> det_sets;
  ASSERT_TRUE(waitForDetectedFrame(saver, 2, det_frame, det_sets));
  EXPECT_TRUE(det_sets.empty());

  StreamManager sm(&dummy_mgr, &saver);
  RecordingSink sink;
  sm.setSink(&sink);

  ASSERT_TRUE(sm.sendFrameForTest(det_frame, /*camera_id=*/2, det_sets));

  // No board → empty corner set list → header reflects 0 sets with no extra
  // bytes appended to the header message.
  ASSERT_GE(sink.messages.size(), 1u);
  ASSERT_EQ(sink.messages[0].size(),
            sizeof(ChunkStartMarker) + sizeof(ChunkHeader));

  ChunkHeader header{};
  std::memcpy(&header,
              sink.messages[0].data() + sizeof(ChunkStartMarker),
              sizeof(header));
  EXPECT_EQ(header.corner_block_size, 0u);
  EXPECT_EQ(header.num_corner_sets, 0u);

  sm.clearSink();
  saver.stop();
}

TEST(StreamChunkingTest, ChunkHeaderAppendsCornerBlockForDetectingFrame) {
  // End-to-end: save mode is CHECKERBOARD2X2, a YUV frame with the fixture
  // pasted into the top-left quadrant gets saveFrame'd; the async detector
  // publishes the processed frame with its corners, then the streamer sends
  // that frame and we read back the CornerSetHeader + corner coordinates.
  std::ifstream f(std::string(CHERUPI_TEST_FIXTURES_DIR) +
                      "/checkerboard_8x11.pgm",
                  std::ios::binary);
  ASSERT_TRUE(f.is_open());
  std::string magic;
  f >> magic;
  ASSERT_EQ(magic, "P5");
  int board_w, board_h, maxval;
  f >> board_w >> board_h >> maxval;
  f.get();
  std::vector<uint8_t> board(static_cast<size_t>(board_w) * board_h);
  f.read(reinterpret_cast<char*>(board.data()), board.size());

  // Frame size so the board fits in one full-res quadrant.
  const uint32_t W = static_cast<uint32_t>(board_w) * 2;
  const uint32_t H = static_cast<uint32_t>(board_h) * 2;

  FrameData frame;
  frame.camera_id = 5;
  frame.frame_id = 11;
  frame.width = W;
  frame.height = H;
  frame.bytes_per_line = W;
  frame.pixel_format = 0x32315559;
  frame.data.assign(static_cast<size_t>(W) * H * 3 / 2, 128);
  for (int y = 0; y < board_h; ++y) {
    std::memcpy(frame.data.data() + static_cast<size_t>(y) * W,
                board.data() + static_cast<size_t>(y) * board_w,
                static_cast<size_t>(board_w));
  }

  ProcessConfig cfg;
  cfg.mode = ProcessMode::CHECKERBOARD2X2;
  cfg.checkerboard_cols = 11;
  cfg.checkerboard_rows = 8;
  cfg.checkerboard_full_res_detection = true;
  cfg.checkerboard_num_threads = 4;
  cfg.writer_threads = 1;
  cfg.output_dir = scratchOutputDir();

  FrameProcessor saver;
  saver.configure(cfg);
  saver.start();
  saver.saveFrame(frame);

  // Wait for the async detector to publish the processed frame + corners.
  FrameData det_frame;
  std::vector<CornerSet> det_sets;
  ASSERT_TRUE(waitForDetectedFrame(saver, frame.camera_id, det_frame, det_sets));

  CameraManager dummy_mgr;
  StreamManager sm(&dummy_mgr, &saver);
  RecordingSink sink;
  sm.setSink(&sink);

  ASSERT_TRUE(sm.sendFrameForTest(det_frame, frame.camera_id, det_sets));
  ASSERT_GE(sink.messages.size(), 1u);

  // Parse marker + header from message 0.
  ChunkStartMarker marker{};
  std::memcpy(&marker, sink.messages[0].data(), sizeof(marker));
  EXPECT_EQ(marker.version, 9u);

  ChunkHeader header{};
  std::memcpy(&header,
              sink.messages[0].data() + sizeof(ChunkStartMarker),
              sizeof(header));
  EXPECT_EQ(header.detection_kind,
            static_cast<uint8_t>(DetectionKind::CHECKERBOARD));
  ASSERT_EQ(header.num_corner_sets, 1u);
  const uint32_t expected_corners = 11u * 8u;  // rows × cols
  ASSERT_EQ(header.corner_block_size,
            sizeof(CornerSetHeader) + expected_corners * 2 * sizeof(float));
  ASSERT_EQ(sink.messages[0].size(),
            sizeof(ChunkStartMarker) + sizeof(ChunkHeader) +
                header.corner_block_size);

  // CornerSetHeader sits immediately after ChunkHeader.
  CornerSetHeader sh{};
  std::memcpy(&sh,
              sink.messages[0].data() + sizeof(ChunkStartMarker) +
                  sizeof(ChunkHeader),
              sizeof(sh));
  EXPECT_EQ(sh.set_id, 0u);          // top-left quadrant (row=0, col=0)
  EXPECT_EQ(sh.flags & 0x01, 0x01);  // full-frame Y-plane coords
  EXPECT_EQ(sh.num_corners, expected_corners);

  // Spot-check the first corner: it must lie inside the top-left quadrant
  // [0, W/2) × [0, H/2).
  float xy[2];
  std::memcpy(xy,
              sink.messages[0].data() + sizeof(ChunkStartMarker) +
                  sizeof(ChunkHeader) + sizeof(CornerSetHeader),
              sizeof(xy));
  EXPECT_GT(xy[0], 0.0f);
  EXPECT_LT(xy[0], static_cast<float>(W) / 2.0f);
  EXPECT_GT(xy[1], 0.0f);
  EXPECT_LT(xy[1], static_cast<float>(H) / 2.0f);

  sm.clearSink();
  saver.stop();
}

TEST(StreamChunkingTest, ChunkHeaderAppendsMarkerBlockForAruco) {
  // Aruco block serialization: two markers (as would come from the detector),
  // each a CornerSet with a marker_id and 4 corners. sendFrameForTest infers
  // the aruco format from the marker_ids, so the header must carry
  // detection_kind=ARUCO and a MarkerSetHeader per marker (with the id) rather
  // than a CornerSetHeader.
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);
  RecordingSink sink;
  sm.setSink(&sink);

  std::vector<CornerSet> sets;
  {
    CornerSet a;
    a.set_id = 0;  // quadrant (whole frame)
    a.marker_id = 23;
    a.corners = {{10.f, 20.f}, {50.f, 20.f}, {50.f, 60.f}, {10.f, 60.f}};
    sets.push_back(a);
    CornerSet b;
    b.set_id = 3;  // bottom-right quadrant (as in aruco2x2)
    b.marker_id = 7;
    b.corners = {{110.f, 120.f}, {150.f, 120.f}, {150.f, 160.f}, {110.f, 160.f}};
    sets.push_back(b);
  }

  FrameData frame = makeSyntheticFrame(StreamManager::CHUNK_SIZE / 2);
  ASSERT_TRUE(sm.sendFrameForTest(frame, /*camera_id=*/0, sets));
  ASSERT_GE(sink.messages.size(), 1u);

  ChunkHeader header{};
  std::memcpy(&header, sink.messages[0].data() + sizeof(ChunkStartMarker),
              sizeof(header));
  EXPECT_EQ(header.detection_kind, static_cast<uint8_t>(DetectionKind::ARUCO));
  ASSERT_EQ(header.num_corner_sets, 2u);

  const uint32_t per_marker =
      sizeof(MarkerSetHeader) + 4u * 2u * sizeof(float);  // 8 + 32 = 40
  ASSERT_EQ(header.corner_block_size, 2u * per_marker);
  ASSERT_EQ(sink.messages[0].size(), sizeof(ChunkStartMarker) +
                                         sizeof(ChunkHeader) +
                                         header.corner_block_size);

  const uint8_t* block =
      sink.messages[0].data() + sizeof(ChunkStartMarker) + sizeof(ChunkHeader);

  // First marker record.
  MarkerSetHeader m0{};
  std::memcpy(&m0, block, sizeof(m0));
  EXPECT_EQ(m0.marker_id, 23);
  EXPECT_EQ(m0.quadrant, 0u);
  EXPECT_EQ(m0.flags & 0x01, 0x01);
  EXPECT_EQ(m0.num_corners, 4u);
  float xy0[2];
  std::memcpy(xy0, block + sizeof(MarkerSetHeader), sizeof(xy0));
  EXPECT_FLOAT_EQ(xy0[0], 10.f);
  EXPECT_FLOAT_EQ(xy0[1], 20.f);

  // Second marker record sits right after the first (header + 4 corners).
  MarkerSetHeader m1{};
  std::memcpy(&m1, block + per_marker, sizeof(m1));
  EXPECT_EQ(m1.marker_id, 7);
  EXPECT_EQ(m1.quadrant, 3u);
  EXPECT_EQ(m1.num_corners, 4u);

  sm.clearSink();
}

TEST(StreamChunkingTest, PrioritySnapshotReflectsSinkAndBackpressure) {
  // What the observer's session sees of the commander's. The pure verdict is
  // covered in stream_priority_test; this checks the session reports its
  // sink, subscriptions and backpressure history truthfully.
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager commander(&dummy_mgr, &dummy_saver, ClientRole::COMMANDER);
  EXPECT_EQ(commander.getRole(), ClientRole::COMMANDER);

  // No commander connected: always clear.
  EXPECT_FALSE(commander.prioritySnapshot().has_sink);
  EXPECT_TRUE(commander.isClearForLowerPriority());

  RecordingSink sink;
  sink.buffered = 2 * StreamManager::SOFT_BUFFER_LIMIT;
  commander.setSink(&sink);
  auto s = commander.prioritySnapshot();
  EXPECT_TRUE(s.has_sink);
  EXPECT_EQ(s.buffered_bytes, sink.buffered);
  // Nothing subscribed (the dummy manager has no cameras), so the commander
  // is not consuming payload bandwidth: clear even with a full buffer.
  EXPECT_FALSE(s.streaming_payload);
  EXPECT_TRUE(commander.isClearForLowerPriority());

  commander.notifyBackpressure(true);
  s = commander.prioritySnapshot();
  EXPECT_TRUE(s.in_backpressure);
  EXPECT_LT(s.since_last_backpressure, stream_priority::kBackpressureHold);

  commander.notifyBackpressure(false);
  s = commander.prioritySnapshot();
  EXPECT_FALSE(s.in_backpressure);
  // The hold window is measured from the entry into backpressure.
  EXPECT_LT(s.since_last_backpressure, stream_priority::kBackpressureHold);

  // A new connection starts with a clean history.
  commander.clearSink();
  commander.setSink(&sink);
  s = commander.prioritySnapshot();
  EXPECT_FALSE(s.in_backpressure);
  EXPECT_GE(s.since_last_backpressure, stream_priority::kBackpressureHold);
  commander.clearSink();
}

TEST(StreamChunkingTest, ObserverSessionSendsWhileCommanderIsClear) {
  // The observer's chunking path consults the commander before every chunk;
  // with the commander clear it must behave exactly like an unlinked session.
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager commander(&dummy_mgr, &dummy_saver, ClientRole::COMMANDER);
  StreamManager observer(&dummy_mgr, &dummy_saver, ClientRole::OBSERVER);
  observer.setYieldTo(&commander);
  EXPECT_EQ(observer.getRole(), ClientRole::OBSERVER);

  RecordingSink observer_sink;
  observer.setSink(&observer_sink);

  const size_t payload = StreamManager::CHUNK_SIZE * 2 + 5;
  FrameData frame = makeSyntheticFrame(payload);
  ASSERT_TRUE(observer.sendFrameForTest(frame, 0));
  EXPECT_EQ(observer_sink.messages.size(), 1u + 3u);

  observer.clearSink();
}

TEST(StreamChunkingTest, ClearingSinkResetsRateControl) {
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);

  RecordingSink sink;
  sm.setSink(&sink);

  // Deliver a small frame so the chunk loop runs at least once.
  FrameData frame = makeSyntheticFrame(StreamManager::CHUNK_SIZE / 2);
  ASSERT_TRUE(sm.sendFrameForTest(frame, 0));

  sm.clearSink();
  // Another send with no sink should fail cleanly rather than crash.
  EXPECT_FALSE(sm.sendFrameForTest(frame, 0));
}

// A sink the streaming thread writes to while the test reads it.
class LockedSink : public FrameSink {
 public:
  bool send(const uint8_t* data, size_t len) override {
    std::lock_guard<std::mutex> lock(m_);
    messages_.emplace_back(data, data + len);
    return true;
  }
  size_t bufferedAmount() const override { return 0; }
  std::vector<std::vector<uint8_t>> messages() {
    std::lock_guard<std::mutex> lock(m_);
    return messages_;
  }

 private:
  std::mutex m_;
  std::vector<std::vector<uint8_t>> messages_;
};

CaptureFrame makeCapture(FrameKind kind, uint32_t capture_id, size_t bytes,
                         bool send_image) {
  auto f = std::make_shared<FrameData>(makeSyntheticFrame(bytes, /*cam_id=*/1));
  f->frame_kind = kind;
  f->capture_id = capture_id;
  CaptureFrame cf;
  cf.frame = std::move(f);
  cf.send_image = send_image;
  return cf;
}

// The headers among `messages` (every message that is not a CHNK packet).
std::vector<ChunkHeader> headersIn(const std::vector<std::vector<uint8_t>>& messages) {
  std::vector<ChunkHeader> out;
  for (const auto& m : messages) {
    ChunkStartMarker marker{};
    if (m.size() < sizeof(marker) + sizeof(ChunkHeader)) continue;
    std::memcpy(&marker, m.data(), sizeof(marker));
    if (marker.magic != 0x4348554Eu) continue;
    ChunkHeader h{};
    std::memcpy(&h, m.data() + sizeof(marker), sizeof(h));
    out.push_back(h);
  }
  return out;
}

TEST(StreamChunkingTest, CaptureFramesGoOutWithoutASubscription) {
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);
  LockedSink sink;
  sm.setSink(&sink);
  // Header-only applies to live frames, not to a capture that asked for its
  // pixels.
  sm.setHeaderOnlyMode(true);

  const size_t payload = StreamManager::CHUNK_SIZE * 2 + 9;
  std::vector<CaptureFrame> frames;
  frames.push_back(makeCapture(FrameKind::TRIGGER, 3, payload, true));
  frames.push_back(makeCapture(FrameKind::STACK, 4, payload, false));
  sm.enqueueCaptures(std::move(frames));

  // 1 header + 3 chunks, then a header alone.
  std::vector<std::vector<uint8_t>> got;
  for (int i = 0; i < 400 && (got.size() < 5 || sm.hasPendingCaptures()); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    got = sink.messages();
  }
  ASSERT_EQ(got.size(), 5u);
  EXPECT_FALSE(sm.hasPendingCaptures());
  const auto headers = headersIn(got);
  ASSERT_EQ(headers.size(), 2u);
  EXPECT_EQ(headers[0].frame_kind, static_cast<uint8_t>(FrameKind::TRIGGER));
  EXPECT_EQ(headers[0].capture_id, 3u);
  EXPECT_EQ(headers[0].camera_id, 1u);
  EXPECT_EQ(headers[0].total_chunks, 3u);
  EXPECT_EQ(headers[0].total_size, payload);
  // send_image false: geometry and metadata, no pixels.
  EXPECT_EQ(headers[1].frame_kind, static_cast<uint8_t>(FrameKind::STACK));
  EXPECT_EQ(headers[1].capture_id, 4u);
  EXPECT_EQ(headers[1].total_chunks, 0u);
  EXPECT_EQ(headers[1].total_size, 0u);
  EXPECT_EQ(headers[1].width, 1920u);

  sm.clearSink();
}

TEST(StreamChunkingTest, CaptureFramesNeedAClient) {
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);

  // Nobody attached: the frames are dropped rather than held forever.
  std::vector<CaptureFrame> frames;
  frames.push_back(makeCapture(FrameKind::TRIGGER, 1, 64, true));
  sm.enqueueCaptures(std::move(frames));
  EXPECT_FALSE(sm.hasPendingCaptures());
}

TEST(StreamChunkingTest, PendingCapturesMakeTheCommanderBusy) {
  CameraManager dummy_mgr;
  FrameProcessor dummy_saver;
  StreamManager sm(&dummy_mgr, &dummy_saver);
  RecordingSink sink;
  sink.buffered = StreamManager::SOFT_BUFFER_LIMIT * 4;  // a congested link
  sm.setSink(&sink);
  EXPECT_TRUE(sm.isClearForLowerPriority());  // no subscriptions, no captures

  std::vector<CaptureFrame> frames;
  frames.push_back(makeCapture(FrameKind::STACK, 1, 64, true));
  sm.enqueueCaptures(std::move(frames));
  // The capture's frames are commander traffic: the observer must yield.
  EXPECT_FALSE(sm.isClearForLowerPriority());
  sm.clearSink();
  EXPECT_FALSE(sm.hasPendingCaptures());
}

}  // namespace
