# cherupi-v4l2 WebSocket Protocol

This document specifies the wire protocol between a client and the `camera_ws_server`. It covers connection and client roles, control commands (JSON text), server responses (JSON text), and the binary chunked frame format.

## 1. Connection

| Item | Value |
|---|---|
| URL | `ws://<host>:9001/` for a **commander**, `ws://<host>:9001/observer` for an **observer** (§1.1) |
| Subprotocol | none |
| Compression | disabled |
| Max payload | 16 MiB |
| Idle timeout | 120 s (the server pings idle sockets, so a silent observer stays connected as long as its library answers pings — browsers and the usual client libraries do) |
| Max backpressure | 10 MiB |
| Concurrent clients | **1 commander + 1 observer** — a further connection in a role whose slot is taken gets HTTP `503 Service Unavailable` during upgrade, with body `Server already has a <role> client` |

On client disconnect the server keeps cameras running (so frame processing can continue, and so the other client keeps receiving frames) and only releases that role's slot.

### 1.1 Client roles

A connection holds one of two roles, fixed at upgrade time by the URL path:

| Role | Path | Access |
|---|---|---|
| **commander** | `/` (also `/commander`, or any path other than `/observer`) | Read-write. Owns the camera lifecycle (`configure` … `stop_cameras`), the camera attributes (`set_lens_position`, `set_exposure_time`, `set_frame_duration`), the process mode and triggers, and its own stream. This is the mission-critical client — e.g. the vision component of a robot controller. |
| **observer** | `/observer` (a trailing slash or query string is tolerated) | Read-only. May discover cameras, query state and limits, and subscribe to frames — with or without payload — but can change nothing. Intended as a CCTV-style telemetry view for humans. |

Clients written before roles existed connect to the bare URL and are therefore commanders; nothing changes for them.

Permitted commands per role:

| Command | commander | observer |
|---|---|---|
| `discover`, `get_state`, `get_frame_duration_limits`, `get_lens_position_limits`, `get_focus_fom_region`, `get_time` | ✓ | ✓ |
| `start_stream`, `stop_stream`, `set_header_only` | ✓ | ✓ (own stream only; see §4.7) |
| `configure`, `unconfigure`, `start_cameras`, `stop_cameras`, `set_process_mode`, `trigger_capture`, `stack_capture`, `reset_frame_counts`, `set_lens_position`, `set_exposure_time`, `set_frame_duration` | ✓ | ✗ → `error` with `code: "forbidden"` (§7) |

The two streams are **independent**: each role has its own subscription set, its own header-only flag and its own rate control, so the commander can have streaming off while the observer watches, and vice versa. When both stream at once the commander has **priority** (§5.8). The observer's subscription is **persistent** across camera stop/start cycles, and the server **pushes `state` messages** to both clients so an observer can wait indefinitely for a commander to start the cameras without polling (§3.1).

Unsolicited messages by role: the `state` push (§3.1) and the `capture_timeout` error (§7.1) go to both clients; `trigger_result` (§4.17) and `stack_result` (§4.19), and the capture frames that follow them (§5.9), go to the commander only.

### Close codes observed/logged
`1000` normal, `1001` going away, `1006` abnormal (no close frame), `1009` message too big, any other treated as unexpected.

## 2. Message Framing

- **Text frames** — JSON commands (client → server) and JSON responses (server → client). Non-text control messages are rejected with an error response.
- **Binary frames** — server → client only. Carry the chunked binary frame protocol (§5). Clients never send binary frames.

All JSON objects the server sends include a `type` field. All JSON commands the client sends include a `cmd` field.

## 3. State Machine

```
                    configure
IDLE ─────────────────────────────────▶ CONFIGURED ──start_cameras──▶ RUNNING
 ▲                                          ▲  │                          │
 │                                          │  │                          │
 └──────────────── unconfigure ─────────────┘  └────── stop_cameras ──────┘
```

- **IDLE** — discovery done, no camera pipeline allocated. Accepts `configure`.
- **CONFIGURED** — camera pipeline configured (libcamera acquired, buffers allocated); not yet capturing. Accepts `start_cameras` (→ RUNNING) or `unconfigure` (→ IDLE, releases pipeline resources).
- **RUNNING** — cameras capturing. `start_stream` / `stop_stream` enable per-camera delivery; `trigger_capture` takes one frame per camera on demand and `stack_capture` (when configured with `raw`) stacks raw frames on demand, both sending their frames to the commander (§5.9) in any process mode. `stop_cameras` returns to CONFIGURED.

To re-configure with a different `CameraConfig`: `unconfigure` (if CONFIGURED) or `stop_cameras` then `unconfigure` (if RUNNING), then `configure`.

Commands rejected outside the required state return an `error` response but do not change state.

### 3.1 State pushes

Every transition is announced to **both** connected clients with an unsolicited `state` message — the same shape as the `get_state` reply (§4.2) — whose `cause` names the command that caused it (`configure`, `unconfigure`, `start_cameras`, `stop_cameras`, or `discover` when it switched sensors and released the cameras, §4.1). The same message is also pushed to a client when the *other* role connects or disconnects (`cause` = `commander_connected`, `commander_disconnected`, `observer_connected`, `observer_disconnected`), so an observer UI can show whether a commander is present.

The push follows the command's own `status` reply on the commander's socket (except `discover`'s, which precedes the `discovery` reply). A client that issues `get_state` should match the reply by `cause: "query"` rather than by type alone.

```json
{"type": "state", "state": "running", "cause": "start_cameras",
 "role": "observer", "commander_connected": true, "observer_connected": true}
```

## 4. Control Protocol (Text / JSON)

All requests have shape `{"cmd": "<name>", ...}`. All responses have shape `{"type": "<kind>", ...}`.

### 4.1 `discover`
Enumerate cameras whose libcamera `properties::Model` contains `sensor` as a
case-insensitive substring. Allowed in any state.

Discovery is kept until a `discover` names a **different** sensor. The first
`discover` that matches at least one camera enumerates libcamera and keeps
that `sensor`. A later call with the same `sensor` (case-insensitive), or with
none, returns the same cameras. A call that matches zero cameras keeps
nothing, so the next call enumerates again (e.g. after a typo, or before the
camera is attached).

**Switching sensors.** A **commander**'s `discover` naming another sensor
re-enumerates for it, from any state, with no server restart: if the current
cameras are RUNNING they are stopped exactly as by `stop_cameras` (captures
cancelled, a `buffer` mode flushed, the commander's subscriptions dropped),
then unconfigured, and `state` is pushed to both clients with `cause:
"discover"`. The reply then carries `"released"` — the state the previous
cameras were in (`"running"` or `"configured"`). Ids are renumbered from 0
over the new cameras; an observer's persistent subscriptions keep their ids
(so now name the new cameras), and those at or past the new camera count are
dropped. Camera settings (`set_lens_position`, `set_exposure_time`,
`set_frame_duration`) belong to each camera, so the new cameras start from
their own. Naming a sensor that matches nothing leaves no cameras. An
**observer**'s `discover` never switches: once cameras are discovered it gets
them, whatever `sensor` it names.

**Request**
```json
{"cmd": "discover", "params": {
  "sensor": "imx519"
}}
```

`params` is optional. `sensor` defaults to `"imx519"` when omitted (preserves
pre-sensor-param behaviour). Any substring that appears in the attached
sensor's reported model name works, e.g. `"imx477"`, `"ov5647"`.

**Response**
```json
{"type": "discovery", "cameras": [
  {"id": 0, "type": "imx519"},
  {"id": 1, "type": "imx519"}
]}
```

When a switch released the previous cameras, the reply also has
`"released": "running"` or `"configured"`.

`id` is the stable index used by `start_stream`, `stop_stream`, and in binary frame headers. `type` is the matched camera's actual libcamera `properties::Model` string (not necessarily equal to the requested `sensor` substring). If no attached camera matches, `cameras` is an empty array — this is not an error.

### 4.2 `get_state`
Query the current state-machine state. Allowed in any state. Clients should send this immediately after connecting to synchronise their local state with the server rather than assuming IDLE.

**Request**
```json
{"cmd": "get_state"}
```

**Response**
```json
{"type": "state", "state": "idle", "cause": "query",
 "role": "commander", "commander_connected": true, "observer_connected": false}
```

| Field | Meaning |
|---|---|
| `state` | `"idle"`, `"configured"` or `"running"` |
| `cause` | `"query"` for a reply; the triggering command or connection event for a push (§3.1) |
| `role` | The recipient's own role, `"commander"` or `"observer"` |
| `commander_connected`, `observer_connected` | Whether each role's slot is currently occupied |

### 4.3 `configure`
Apply identical configuration to all cameras. Required state: **IDLE**.

**Request**
```json
{"cmd": "configure", "params": {
  "width": 2328,
  "height": 1748,
  "output_width": 256,
  "output_height": 192,
  "color_space": "sycc",
  "raw": false
}}
```

All fields under `params` are optional; omitted fields keep server defaults (see `CameraConfig` in `types.hpp`).

**`raw`** (default `false`): also capture each frame's raw Bayer image, unpacked to 16 bits per sample, for `stack_capture` (§4.19). The YUV420 stream is unchanged. Without it the Pi 5 frontend stores the raw image with PISP_COMP1, a lossy compression whose error a stack would accumulate; unpacked, each raw buffer is `width × height × 2` bytes (24.7 MB at 4056×3040), so it costs memory and bus bandwidth even while nothing is being stacked. `stack_capture` refuses to run without it.

**Output pixel format:** YUV420 (`V4L2_PIX_FMT_YUV420`), reflected in every binary frame header's `pixel_format` FourCC.

**`width` × `height` must be one of the sensor's native modes** (as listed by `rpicam-hello --list-cameras`). The server pins libcamera to that mode, taking the mode's own raw bit depth from what the sensor advertises — it differs per mode on some sensors (IMX477: `1332x990` is 10-bit, `2028x1080` / `2028x1520` / `4056x3040` are 12-bit). Any other size fails with `error` `"Failed to configure cameras"`, and the server log lists the available modes.

**`output_width` × `output_height`** (default: `width` × `height`): the size of the YUV420 stream, scaled from the sensor mode by the ISP. The field of view stays the mode's (no crop); only the stream gets smaller, e.g. `256 × 192` from the `2328 × 1748` mode for a low-latency, low-bandwidth stream. libcamera may round it to what the ISP supports (then logged as adjusted); every frame header's `width` / `height` and the reply's `output` give the size actually streamed. Frame-geometry quantities (detections, the FocusFoM region's `frame_*`) are in output pixels; the raw stream (`raw`) stays at the sensor mode's size.

**`color_space`** (default: libcamera's choice for the video role): the YUV stream's colour space — `"sycc"` (sRGB primaries and transfer function, BT.601 matrix, full range: decode with full-range BT.601 to get sRGB), `"smpte170m"` or `"rec709"` (both limited range). Any other value fails the configure. The reply's `output.color_space` is what libcamera actually set (it may adjust).

**Response (success)** → `status`, carrying the FocusFoM region for the configured mode (§4.18):
```json
{"type": "status", "message": "Configured: 2328x1748 YUV420",
 "focus_fom_region": {"x": 580, "y": 436, "width": 1160, "height": 872,
                      "frame_width": 2328, "frame_height": 1748,
                      "grid": {"size": 8, "first_col": 2, "first_row": 2,
                               "num_cols": 4, "num_rows": 4}}}
```
`focus_fom_region` has the same fields as the `get_focus_fom_region` reply (§4.18) minus `type`; it is `null` only if no camera was configured. `output` is `{"width", "height", "sensor_width", "sensor_height", "color_space"}`: the YUV stream's size, the sensor mode it is scaled from, and its colour space as libcamera configured it (`ColorSpace::toString()`, e.g. `"sYCC"`).

The reply also carries `raw`: `null` unless configured with `raw: true`, else the raw stream as libcamera set it up — `{"format": "SBGGR16", "width": 4056, "height": 3040, "stride": 8112, "bit_depth": 12}`. `bit_depth` is the sensor mode's; samples are left-justified in 16 bits (a 12-bit value `v` reads as `v << 4`).

**Response (failure)** → `error`.

On success the server transitions to **CONFIGURED**.

### 4.4 `unconfigure`
Release the camera pipeline resources (libcamera, buffers, mappings) and return to **IDLE**. Required state: **CONFIGURED**. After `unconfigure`, the client must `configure` again before `start_cameras`.

**Request**
```json
{"cmd": "unconfigure"}
```

**Response (success)** → `status`:
```json
{"type": "status", "message": "Unconfigured: returned to IDLE"}
```
**Response (failure)** → `error` (wrong state, or libcamera resource release failed).

Use `unconfigure` when you want to apply a new `CameraConfig` to the existing server process without disconnecting. The intended flow is `stop_cameras` (if RUNNING) → `unconfigure` → `configure`.

### 4.5 `set_process_mode`
Configure the optional on-device frame-processing pipeline (detection and/or saving). Can be called in any state; takes effect when cameras start.

> Renamed from `set_save_mode` (see changelog). The `mode` values are unchanged; a new `save_frames` param decouples detection from disk writing.

**Request**
```json
{"cmd": "set_process_mode", "mode": "none|buffer|batch|checkerboard|checkerboard2x2|aruco|aruco2x2", "params": {
  "save_frames": true,
  "output_dir": ".",
  "prepend_timestamp_to_dir": false,
  "batch_size": 10,
  "writer_threads": 4,
  "checkerboard_rows": 8,
  "checkerboard_cols": 11,
  "checkerboard_full_res_detection": false,
  "checkerboard_num_threads": 4,
  "checkerboard_subpix_window": 15,
  "aruco_full_res_detection": false,
  "aruco_num_threads": 4,
  "aruco_corner_refine": false,
  "aruco_edge_refine": true,
  "aruco_edge_gamma": 2.2,
  "backlog_max_bytes": 0,
  "disk_write_bytes_per_sec": 0,
  "allow_overcommit": false
}}
```

`mode` required; `params` and all its members optional.

The mode names **what is done to each captured frame** — its post-processing. Whether processed frames are also written to disk is a separate axis: `save_frames` (default `true`).

On-demand captures are not modes. `trigger_capture` (§4.17) and `stack_capture` (§4.19) run in any mode; each frame they produce gets the **mode's detection**, with the mode's params (none in `none` / `buffer` / `batch`), and is **never saved** — the mode's saving applies to live frames only. The frames go to the commander (§5.9); keeping them is the client's job.

| Mode | Behavior |
|---|---|
| `none` | No processing |
| `buffer` | Held in RAM; flushed to disk on `stop_cameras`. Bounded by `backlog_max_bytes` — see [§4.5.1](#451-resource-guards). Nothing is written before the flush, so this mode's entire capacity is that budget. |
| `batch` | Multi-threaded writer; `writer_threads` workers, flushes every `batch_size` frames |
| `checkerboard` | Detect an OpenCV checkerboard; report its corners to the streaming client (§5.4.1). When `save_frames`, also save frames in which a checkerboard is detected |
| `checkerboard2x2` | Split each frame's Y plane into 4 equal quadrants and detect a checkerboard in each; report the corners of every detecting quadrant. When `save_frames`, save the whole frame if **any** quadrant detects. The Y plane is built the same way as `checkerboard` (full-res or 2x2-subsampled per `checkerboard_full_res_detection`) and then split, so each sub-frame is half-width × half-height of that buffer. The 4 detections run in parallel, batched by `checkerboard_num_threads` (clamped to `[1, 4]`). |
| `aruco` | Detect ArUco/AprilTag markers (`cv::aruco::detectMarkers`, dictionary hard-coded `DICT_APRILTAG_16h5`) on the Y plane (full-res or 2x2-subsampled per `aruco_full_res_detection`); report each marker's **id** and **4 corners** to the streaming client (§5.4.2). When `save_frames`, also save frames in which at least one marker is detected. |
| `aruco2x2` | Split each frame's Y plane into 4 equal quadrants (same construction as `aruco`) and detect markers in each; report every detected marker. When `save_frames`, save the whole frame if **any** quadrant detects. The 4 detections run in parallel, batched by `aruco_num_threads` (clamped to `[1, 4]`). A marker straddling a quadrant boundary may be reported by more than one quadrant, or missed if it lands in no single quadrant intact. |

`save_frames` (default `true`): when `false`, disk writing is disabled while detection still runs and still streams its side-products (corners/markers). In a detector mode this is the **optimized detection-only pipeline** — the writer pool is never started and the per-detection full-frame copy into the write queue is skipped, so `frames_saved` stays `0`. For `buffer`/`batch` (which have no side-product) `false` simply produces no output.

`checkerboard_*` fields apply to `checkerboard` / `checkerboard2x2`; `aruco_*` fields apply to `aruco` / `aruco2x2` — to live frames and captured ones alike. `aruco_corner_refine` selects OpenCV's corner-refinement method: `false` ⇒ `CORNER_REFINE_NONE` (fastest, raw quad corners; the real-time default), `true` ⇒ `CORNER_REFINE_SUBPIX` (sub-pixel corners, slower). If `prepend_timestamp_to_dir` is true, a timestamp is prepended to `output_dir`. `output_dir`, `prepend_timestamp_to_dir`, `batch_size`, and `writer_threads` are ignored when `save_frames` is `false`.

`checkerboard_subpix_window` (default `15`) refines every reported checkerboard corner with `cv::cornerSubPix` on the **full-resolution** Y plane, whatever resolution detection ran at (`checkerboard_full_res_detection`); `0` disables it and reports `findChessboardCornersSB`'s corners as-is. The value is the window half-size in full-frame pixels, shrunk per board to 40 % of the smallest spacing between neighbouring corners so the window never reaches the next corner. `findChessboardCornersSB` alone is noisy and biased: measured on a stationary 11×8 board with an IMX477 at 4056×3040 (2x-subsampled detection), its corners scatter ~0.12 px RMS frame to frame and sit up to several px off the true corner where the board is defocused; refined, the scatter is ~0.025 px. Cost on a Pi 5 at that resolution: ~4 ms per board at `15`, ~22 ms at `40`, against ~400 ms for the detection itself. In `checkerboard2x2` each detecting quadrant's board is refined the same way.

`aruco_edge_refine` (default `true`) re-derives each reported marker's corners from its **edges** after OpenCV has detected and identified it. Every corner OpenCV offers — the thresholded contour's quad, `cornerSubPix` — is estimated *at* the corner, where a blurred L-corner is rounded, and on the luma the ISP delivers, which is gamma-encoded, so the half-level crossing of a soft edge falls on the dark side of the true edge; both pull every corner inward. Measured on a Camera Module 3 Wide at 4608 px (10–90 % edge width 4–6 px): ~1 px per corner, every ~95 px tag reading ~2 % small and a five-tag pose solve left with a 2–3 px systematic residual. The edge fit samples the luma across the middle 60 % of each edge (away from the corners, where a symmetric blur leaves the half-level crossing unbiased), decoded to linear light through `aruco_edge_gamma` (`luma_linear = 255·(Y/255)^gamma`; `2.2` is what that camera's output measured as, restoring the tags to size within 0.04 %; `1.0` fits the encoded luma as-is), fits a line per edge and intersects adjacent lines. A marker whose fit does not hold (too little contrast, too few edge points, a corner moving more than max(3 px, 10 % of the side)) keeps OpenCV's corners unchanged, and the reported corner order and count are unaffected. Costs microseconds per marker.

All four detector modes (`checkerboard`, `checkerboard2x2`, `aruco`, `aruco2x2`) run detection **best-effort** on a worker thread off the capture path: because detection is CPU-bound (tens–hundreds of ms per frame) it cannot keep up with a high capture rate, so frames that arrive while the detector is busy are skipped (latest-frame-wins into the detector). Streaming is gated on the detector — **only frames the detector actually processed are streamed to the client**, each carrying its detection result (this is independent of `save_frames`). See §5.4 and §5.7.

**Response** → `status` (`"Process mode configured: <mode>"`) or `error` on invalid mode.

#### 4.5.1 Resource guards

A mode that retains every frame (`buffer`) or writes every frame (`batch`) builds
a backlog whenever it outruns its sink. Uncapped, that backlog grows until the
kernel OOM-kills the server mid-capture — and on the way there the swap thrash
starves libcamera's completion thread past the RPi dequeue watchdog, which kills
the capture pipeline permanently (see [§7.1](#71-capture-timeouts)). At
4608x2592 YUV420 one frame is 17.9 MB, so on a 1 GB Pi 5 this takes about
**54 frames** — under half a minute at 2 fps.

Three params bound that, all optional:

| Param | Default | Meaning |
|---|---|---|
| `backlog_max_bytes` | `0` | Ceiling on RAM held by frames captured but not yet written (`buffer`'s store plus the writer pool's queue). `0` ⇒ the server derives one: half of `MemAvailable`, clamped to `[64 MiB, 2 GiB]`. |
| `disk_write_bytes_per_sec` | `0` | Sustained write throughput of `output_dir`'s filesystem, used by the `start_cameras` feasibility check. `0` ⇒ the server measures it once with a 32 MiB `O_DIRECT` probe (adds ~1.5 s to the first `start_cameras` in `batch` mode). |
| `allow_overcommit` | `false` | Start even when the feasibility check says the mode cannot keep up. The check still runs and still logs; it just stops refusing. |

**On reaching the budget** the server keeps the frames it has already accepted
and refuses new ones, so a flush yields a usable contiguous *prefix* of the
capture rather than a scattered set of survivors. It logs one warning and then
counts silently; the total is reported as `frames_dropped_backlog` in the
`stop_cameras` reply (§4.9) and in a `capture_timeout` error (§7.1). A non-zero
count means the recording has a gap.

### 4.6 `start_cameras`
Required state: **CONFIGURED**. Starts frame processing (if non-`none`) and all capture pipelines; transitions to **RUNNING** on success.

```json
{"cmd": "start_cameras"}
```
Response: `status` or `error`.

Beyond the usual wrong-state failure, this **refuses to start** when the
configured mode provably cannot keep up with the camera on this hardware, and
the `error` message names the arithmetic. Two checks run, both skipped when
`allow_overcommit` is set:

- **`batch` vs. disk throughput** — `bytes_per_frame x fps x cameras` against
  the measured (or declared) write rate of `output_dir`. Only `batch` writes
  every captured frame continuously; the detector modes write only what they
  detect, which has no rate to check ahead of time.
- **`buffer` vs. the backlog budget** — refused only when the budget cannot hold
  even two seconds of capture, which is a misconfiguration rather than an
  intent. A budget that holds a short-but-deliberate window is allowed, and
  degrades by dropping frames at the ceiling.

Example refusal:

```json
{
  "type": "error",
  "message": "batch mode at 17.9 MB/frame x 2.00 fps needs 35.8 MB/s, but this filesystem sustains only 21.0 MB/s (1.7x too slow). ..."
}
```

### 4.7 `start_stream`
Subscribe the **calling connection** to binary delivery for one camera. Each role has its own subscription set; this command never affects the other client's stream.

```json
{"cmd": "start_stream", "camera_id": 0, "max_fps": 5, "subsample": 2}
```

| Field | Type | Default | Meaning |
|---|---|---|---|
| `camera_id` | integer | *(required)* | A camera id from `discover`. |
| `max_fps` | number ≥ 0 | `0` | Cap on the frames per second delivered for this camera; `0` = uncapped. Enforced latest-wins: when the cap next allows a send, the newest available frame is sent, so a capped stream never lags capture. |
| `subsample` | `1`, `2`, `4` or `8` | `1` | Decimate the streamed YUV420 payload by this factor in each dimension (box average of a `subsample × subsample` block; `2` cuts the payload to a quarter). The frame header's `width`/`height`/`bytes_per_line` and any detection block describe the **decimated** frame (§5.3, §5.4). Header-only frames report the decimated geometry too. |

Re-issuing `start_stream` for a camera that is already subscribed updates its options in place.

**Required state:** a **commander** needs **RUNNING**, and its subscriptions are cleared by `stop_cameras` and by its disconnect. An **observer** may subscribe in **any state** — the subscription is **persistent**: it survives `stop_cameras` / `start_cameras` cycles (frames simply stop and resume) and is cleared only by `stop_stream` or the observer's own disconnect. Cameras must have been discovered (by either client) so `camera_id` can be validated.

Response: `status` (`"Started streaming camera 0"`, followed by the non-default options and, for an observer subscribing while the cameras are not running, `" - subscribed; frames will flow once the cameras are running"`) or `error` (unknown `camera_id`, invalid option, commander outside RUNNING).

### 4.8 `stop_stream`
Stop binary delivery for one camera on the calling connection. Cameras keep capturing; the other client's stream is unaffected.

```json
{"cmd": "stop_stream", "camera_id": 0}
```
Response: `status` or `error` (if camera wasn't streaming).

### 4.9 `stop_cameras`
Required state: **RUNNING**. Drops the commander's subscriptions, cancels a `trigger_capture` or `stack_capture` still waiting on cameras (its ack arrives with `cancelled: true`; a cancelled trigger still sends the frames it already took, §4.17, §4.19), stops capture, flushes pending saves, returns to **CONFIGURED**. Capture frames already queued for the commander keep going out (§5.9). The observer's subscriptions are kept (§4.7); it resumes on the next `start_cameras`.

```json
{"cmd": "stop_cameras"}
```

**Response** — extended `status`:
```json
{
  "type": "status",
  "message": "All cameras stopped",
  "frames_saved": 1234,
  "bytes_written": 567890123,
  "frames_dropped_backlog": 0
}
```

`frames_saved`, `bytes_written` and `frames_dropped_backlog` are totals for the
capture session that just ended — they are zeroed by `start_cameras`, not
carried across sessions of one server process. `frames_dropped_backlog` counts
frames refused because the backlog budget was full (§4.5.1). Non-zero ⇒
capture outran its sink and the recording has a gap.

### 4.10 `reset_frame_counts`
Zeros `frame_counter`, `frames_dropped` on every camera and `frames_saved` on the saver. Allowed in any state.

```json
{"cmd": "reset_frame_counts"}
```
Response: `status`.

### 4.11 `set_header_only`
Toggle header-only streaming mode **for the calling connection** (each role has its own flag). When enabled, streamed frames carry a chunk header with `total_chunks = 0` and `total_size = 0`, and **no `CHNK` data packets follow**. Useful for timing/metadata probes without transferring pixel bytes.

```json
{"cmd": "set_header_only", "enabled": true}
```
`enabled` defaults to `false` if omitted. Response: `status`.

### 4.12 `set_lens_position`
Set the focus mode. Required state: **CONFIGURED** or **RUNNING** (rejected in IDLE; no camera pipeline exists there).

Single field `lens_position` (number, dioptres):

- **`lens_position < 0`** (e.g. `-1`) — engage continuous autofocus (`AfMode = AfModeContinuous`). This is also the server's default at first start, so a fresh session is already in autofocus without sending this command.
- **`lens_position >= 0`** — manual focus at that lens position (`AfMode = AfModeManual`, `LensPosition = lens_position`). The useful range depends on the attached sensor and its libcamera tuning JSON's `rpi.af` `map` (which clamps the actual usable range); the IMX519 module's is roughly `0.0` (infinity) to `~10.0` (closest macro). The server caps positive values at `32.0` to reject obvious garbage — this cap is a sanity bound, **not** the hardware range; use `get_lens_position_limits` (§4.16) to discover the real `min`/`max`.

The setting is **global** — every discovered camera receives the same value.

**Request**
```json
{"cmd": "set_lens_position", "lens_position": -1}
```
```json
{"cmd": "set_lens_position", "lens_position": 4.5}
```

**Response (success)** → `status` (`"Lens position: continuous autofocus"` or `"Lens position: manual @ <value> dioptres"`).
**Response (failure)** → `error` (wrong state, missing or non-numeric `lens_position`, non-finite, or `> 32.0`).

In **CONFIGURED** the value is stashed and applied at the next `start_cameras` (via libcamera's initial `ControlList`). In **RUNNING** it is attached to the next requeued capture request and takes effect within ~1 frame. The setting persists across `stop_cameras` / `start_cameras` cycles within the same session.

This command only *requests* a focus state. To read back the focus the IPA actually applied to each delivered frame — including the per-frame position chosen by continuous/auto AF — use the `lens_position` and `af_state` fields in the binary frame header (§5.3). Its `focus_fom` field reports how sharp each frame came out (§4.18).

**libcamera prerequisite:** the deployed libcamera tuning JSON for the attached sensor must include the `rpi.af` algorithm block (the apt-installed Pi tuning ships with it for IMX519). Without it, libcamera silently ignores `AfMode` / `LensPosition`. On IMX519, the PDAF parsing patch is optional — without it, continuous AF still works via CDAF, just with slower hunt.

### 4.13 `set_exposure_time`
Set the exposure (shutter) mode. Required state: **CONFIGURED** or **RUNNING** (rejected in IDLE; no camera pipeline exists there).

Single field `exposure_time` (integer, microseconds):

- **`exposure_time < 0`** (e.g. `-1`) — engage auto AE (`ExposureTimeMode = ExposureTimeModeAuto`). This is also the server's default at first start.
- **`exposure_time > 0`** — manual shutter at that duration (`ExposureTimeMode = ExposureTimeModeManual`, `ExposureTime = exposure_time`). Valid range: `[1, 1000000]` µs (1 µs to 1 s).
- **`exposure_time == 0`** — rejected (not a physical shutter duration).

The setting is **global** — every discovered camera receives the same value.

**Request**
```json
{"cmd": "set_exposure_time", "exposure_time": -1}
```
```json
{"cmd": "set_exposure_time", "exposure_time": 10000}
```

**Response (success)** → `status` (`"Exposure time: auto AE"` or `"Exposure time: manual @ <value> µs"`).
**Response (failure)** → `error` (wrong state, missing or non-numeric `exposure_time`, `== 0`, or `> 1000000`).

In **CONFIGURED** the value is stashed and applied at the next `start_cameras` (via libcamera's initial `ControlList`). In **RUNNING** it is attached to the next requeued capture request and takes effect within ~1 frame. The setting persists across `stop_cameras` / `start_cameras` cycles within the same session.

### 4.14 `set_frame_duration`
Lock the per-frame interval (and therefore the framerate) by setting libcamera's `FrameDurationLimits` to `{frame_duration, frame_duration}`. Required state: **CONFIGURED** or **RUNNING** (rejected in IDLE; no camera pipeline exists there).

Single field `frame_duration` (integer, microseconds):

- **`frame_duration <= 0`** — **unset**. At the next `start_cameras` no `FrameDurationLimits` is applied (libcamera defaults — frame interval driven by exposure). When unset mid-stream, the previous lock is released by applying the sensor's hardware max range to the next requeued request.
- **`frame_duration > 0`** — lock both min and max to that value. E.g. `33333` µs ≈ 30 fps, `16667` µs ≈ 60 fps. Valid range: `[1, 1000000000]` µs. libcamera silently clamps to the sensor's hardware-supported range; use `get_frame_duration_limits` to discover it.

The setting is **global** — every discovered camera receives the same value. Server default at first start is **unset**.

**Request**
```json
{"cmd": "set_frame_duration", "frame_duration": 33333}
```
```json
{"cmd": "set_frame_duration", "frame_duration": -1}
```

**Response (success)** → `status` (`"Frame duration: unset"` or `"Frame duration: locked @ <value> µs"`).
**Response (failure)** → `error` (wrong state, missing or non-numeric `frame_duration`, or `> 1000000000`).

In **CONFIGURED** the value is stashed and applied at the next `start_cameras` (via libcamera's initial `ControlList`). In **RUNNING** it is attached to the next requeued capture request and takes effect within ~1 frame. The setting persists across `stop_cameras` / `start_cameras` cycles within the same session.

Note: with manual exposure (`set_exposure_time` > 0), the effective frame rate is bounded by `max(exposure_time, frame_duration)` — libcamera cannot deliver frames faster than the shutter integrates.

### 4.15 `get_frame_duration_limits`
Query the sensor's hardware `FrameDurationLimits` range and the currently-applied lock (if any). Required state: **CONFIGURED** or **RUNNING** (the limits come from libcamera's `ControlInfoMap`, which is only populated after `configure`).

**Request**
```json
{"cmd": "get_frame_duration_limits"}
```

**Response**
```json
{
  "type": "frame_duration_limits",
  "min": 33333,
  "max": 120000000,
  "num_cameras": 4,
  "current": {"min": 33333, "max": 33333}
}
```

| Field | Type | Notes |
|---|---|---|
| `min` | integer | Minimum frame duration in µs as reported by libcamera's `ControlInfoMap` for this camera |
| `max` | integer | Maximum frame duration in µs as reported by libcamera |
| `num_cameras` | integer | Number of logical libcamera cameras currently configured (always `1` with the Arducam quad-board which presents all physical sensors as a single camera) |
| `current` | object \| `null` | `{min, max}` when a lock is in effect (currently `min == max`); `null` when unset |

All discovered cameras on a given server run the same sensor type (selected via the `sensor` param of `discover`, §4.1), so the response carries a single shared range rather than per-camera entries.

**Important — advertised limits vs. achievable rate:** `min` is what libcamera's driver reports as the underlying sensor's hardware capability. With a multi-sensor consolidation board (e.g. the Arducam quad-camera kit), the driver presents all 4 physical sensors as one logical camera and internally manages cycling or synchronising them. This internal overhead means the actual achievable frame duration is **higher than `min`** — empirically, with the Arducam 16MP IMX519 quad-camera kit on Pi 5, `min=33333 µs` (30 fps advertised) yields approximately **15 fps** in practice. Always use `frame_duration_us` from the binary frame header (§5.3) to measure the frame rate actually being delivered at runtime, rather than relying on `min`.

### 4.16 `get_lens_position_limits`
Query the camera's hardware `LensPosition` range — the focus range the IPA advertises. Required state: **CONFIGURED** or **RUNNING** (the limits come from libcamera's `ControlInfoMap`, which is only populated after `configure`).

**Request**
```json
{"cmd": "get_lens_position_limits"}
```

**Response**
```json
{
  "type": "lens_position_limits",
  "min": 0.0,
  "max": 10.0,
  "default": 1.0,
  "num_cameras": 4
}
```

| Field | Type | Notes |
|---|---|---|
| `min` | number \| `null` | Minimum lens position in dioptres (`0.0` = infinity focus) from libcamera's `ControlInfoMap`. `null` when the module has no focuser (fixed focus) or the control is otherwise unavailable. |
| `max` | number \| `null` | Maximum lens position in dioptres (closest macro; closest focus distance ≈ `1 / max` metres). `null` as above. |
| `default` | number \| `null` | The IPA's default lens position in dioptres. `null` if the pipeline advertises no default, or as above. |
| `num_cameras` | integer | Number of logical libcamera cameras currently configured (always `1` with the Arducam quad-board, which presents all physical sensors as a single camera). |

All discovered cameras on a given server run the same sensor type (selected via the `sensor` param of `discover`, §4.1), so the response carries a single shared range rather than per-camera entries.

Unlike `get_frame_duration_limits` (which uses `{0, 0}` to mean "unavailable"), the lens-range fields use JSON `null` for "unavailable", because `0` dioptres (infinity focus) is itself a valid limit. Clients should fall back to a sensible default range when a field is `null`.

### 4.17 `trigger_capture`
Required state: **RUNNING**, in **any** process mode. Commander only. Takes one frame per armed camera and sends it to the commander — the shutter button of the protocol. Nothing is saved on the server.

**Request**
```json
{"cmd": "trigger_capture", "camera_id": 0, "skip_frames": 0, "send_image": true}
```

| Field | Type | Default | Meaning |
|---|---|---|---|
| `camera_id` | integer 0..255 | *(absent)* | Trigger only this camera. When omitted, **every running camera** is armed and the trigger completes when all of them have delivered — the right shape for a multi-camera rig where all views must correspond to the same pose. Errors if the named camera isn't running. |
| `skip_frames` | integer 0..100 | `0` | Frames to discard **per camera** before the one that is kept. `0` takes the very next frame each camera delivers. Raise it when the frame already in flight when the trigger arrives may still be blurred — e.g. an arm that has only just come to rest. |
| `send_image` | boolean | `true` | Whether each frame carries its pixels. `false` sends the header and detection block only (§5.9) — the frame's metadata and, in a detector mode, its corners. Independent of `set_header_only`. |

**Response** → `trigger_result`, sent **asynchronously** once every armed camera has delivered its frame. This is the signal a robot loop waits on before moving again: the frames have been taken, though they may still be being detected or sent.

```json
{"type": "trigger_result", "trigger_id": 3, "cancelled": false,
 "captures": [{"camera_id": 0, "frame_id": 412}]}
```

| Field | Type | Meaning |
|---|---|---|
| `trigger_id` | integer | Monotonic per-session id, starting at `1` and reset by `start_cameras`. The frames carry it as `capture_id` (§5.3). |
| `cancelled` | boolean | `true` when capture stopped (`stop_cameras`) while the trigger was still waiting on a camera. `captures` then holds only the cameras that did deliver, so a waiting client is never left hanging. |
| `captures[]` | array | One entry per camera that delivered, **in delivery order** (not `camera_id` order): `camera_id` and the taken frame's `frame_id`. |

**The frames.** After the ack, each camera in `captures[]` sends its frame, in the same order: `frame_kind = 2`, `capture_id` = the `trigger_id`, the YUV420 frame as captured (full resolution) and, in a detector mode, the mode's detection on it in the detection block (§5.4). A frame is detected even if the live detector is busy, so a detector mode takes a few hundred ms longer to deliver it. Delivery follows §5.9.

Only **one capture — trigger or stack — may be outstanding at a time**: from the request until its frames have been sent, another `trigger_capture` or `stack_capture` returns an `error` (`"A capture is already in progress: …"`) rather than queueing, so the request↔ack correspondence in a robot loop is never ambiguous. Frames arriving while no trigger is armed, and further frames from a camera already served by the pending trigger, are not taken.

Errors: not RUNNING, an invalid field, named camera not running, no running cameras, or a capture already in progress.

### 4.18 `get_focus_fom_region`
Query the image region averaged into the per-frame `focus_fom` (libcamera `FocusFoM`) carried in every binary frame header (§5.3). Required state: **CONFIGURED** or **RUNNING** (the region depends on the configured sensor mode). Allowed for observers. The `configure` reply carries the same object (§4.3), so a commander does not need to ask; an observer, or a client that connects after `configure`, does.

**Request**
```json
{"cmd": "get_focus_fom_region"}
```

**Response**
```json
{
  "type": "focus_fom_region",
  "x": 580, "y": 436, "width": 1160, "height": 872,
  "frame_width": 2328, "frame_height": 1748,
  "grid": {"size": 8, "first_col": 2, "first_row": 2, "num_cols": 4, "num_rows": 4}
}
```

| Field | Type | Meaning |
|---|---|---|
| `x`, `y`, `width`, `height` | integer | The averaged rectangle, in **full-resolution** output-frame pixels (`frame_width` x `frame_height`). On a subsampled stream (§4.7) divide by the stream's factor, as the frame geometry is. |
| `frame_width`, `frame_height` | integer | The configured output frame size the rectangle is expressed in. |
| `grid` | object | The statistics grid cells the IPA averages: columns `[first_col, first_col + num_cols)` and rows `[first_row, first_row + num_rows)` of a `size` x `size` grid. |

**Where the region comes from.** `FocusFoM` is computed by libcamera's Raspberry Pi IPA, not by this server. The Pi 5 (PiSP) frontend measures contrast on the raw sensor image over an **8 x 8 grid** whose cells are `max(2, (dimension / 8) & ~1)` pixels — truncated to even, so the grid starts at the top-left corner and falls a few pixels short of the right and bottom edges. The IPA then averages rows `[rows/3, rows - rows/3)` and columns `[cols/4, cols - cols/4)`, which on the 8 x 8 grid is cells **2-5 on both axes: the middle half of the frame, horizontally and vertically**. Nothing can move it — `AfWindows` / `AfMetering` steer only the autofocus algorithm, not this metric — so it is fixed for a configured mode and reported once rather than per frame. The server derives it from that geometry (`focus_region.hpp`); it is not read back from libcamera.

Errors: not CONFIGURED/RUNNING.

### 4.19 `stack_capture`
Required state: **RUNNING**, with the cameras configured with `raw: true` (§4.3). Allowed in **any** process mode. Commander only. Nothing is saved on the server.

Averages `num_frames` consecutive raw Bayer frames per camera into one image, runs the process mode's detection on it, and sends it to the commander. On a still rig a corner's frame-to-frame scatter is photon noise, so it falls as 1/√N — but only if the frames' noise is independent, which the ISP's YUV output is not (its temporal denoise correlates consecutive frames, so stacking YUV gains ~1.5× over 32 frames). Raw frames are taken before the ISP. Measured on an IMX477 at 4056×3040 with an 11×8 board, gain 1, 50 ms: **0.0154 px** for one frame, **0.0029 px** for 32.

**Request**
```json
{"cmd": "stack_capture", "camera_id": 0, "num_frames": 32,
 "exposure_time": 50000, "analogue_gain": 1.0, "skip_frames": 0,
 "send_image": true}
```

| Field | Type | Default | Meaning |
|---|---|---|---|
| `camera_id` | integer | *(absent)* | Stack only this camera. Omitted ⇒ every running camera, each its own stack; the result comes when all are done. |
| `num_frames` | integer 1..1024 | `16` | Frames summed per camera. |
| `exposure_time` | integer µs, 1..10 000 000 | *(absent)* | Pin the exposure for the stack. Rejected if longer than a locked frame duration (`set_frame_duration`), which would clamp it. |
| `analogue_gain` | number 1..64 | `1.0` with `exposure_time`, else *(absent)* | Pin the analogue gain for the stack. Defaults to 1 when only an exposure is given: left to the AGC, the gain would come back down to undo the longer exposure. Clamped to the sensor mode's range as libcamera reports it (shared by all the stacked cameras), since libcamera would clamp it anyway and the stack would wait for a gain no frame reports: the IMX708's minimum is 1.1228, so the default of 1 stacks at 1.1228 there. `stack_result` reports the gain used. |
| `skip_frames` | integer 0..100 | `0` | Frames to discard after the pinned settings have arrived, before summing. |
| `send_image` | boolean | `true` | Whether each stacked image carries its pixels. `false` sends the header and detection block only (§5.9) — the corners without the 12 MB of float32. Independent of `set_header_only`. |

**Detection** follows the process mode (§4.5), with its params: none in `none` / `buffer` / `batch`; the board or marker detector in the detector modes. `checkerboard_subpix_window` applies as on live frames, halved for the binned image; `*_full_res_detection` does not apply (the stack is always the half-resolution image).

**What happens, per camera.**
1. If `exposure_time` / `analogue_gain` are set, they replace the preview settings on the camera's next request (live frames, if streamed, show them too).
2. Raw frames are ignored until one whose metadata reports the pinned settings arrives (exposure within max(2 %, 100 µs), gain within 2 % + 0.01). This takes a few frames, because the requests already queued go first. Then `skip_frames` more are discarded. If the settings have not arrived after 30 frames, the camera fails with an `error` naming what it reports instead.
3. The next `num_frames` raw frames are summed per 2×2 Bayer quad (R+G+G+B: linear in radiance for a neutral target, no demosaic), on the capture thread (~30 ms per 12 MP frame on a Pi 5). All summed frames must share one exposure/gain: if a frame's differs from the first summed one (under auto exposure the AGC may still be moving), the sum restarts from that frame and the frames thrown away count in `frames_rejected`. The camera fails once more than max(`num_frames`, 30) have been thrown away — pin `exposure_time` to stack reliably.
4. The camera gets its preview settings back. Once every armed camera is done, a worker thread forms the images and replies with `stack_result`, then detects on each image (a gamma-2.2 8-bit rendering for `findChessboardCornersSB` / `detectMarkers`; `cornerSubPix` or the ArUco edge fit on the float image, so the stack's precision survives) and sends it.

**Response** → `stack_result`, sent **asynchronously** when every armed camera has finished (or failed) — the frames are taken, so a robot may move. There is no synchronous acknowledgement; a refused request gets an immediate `error`.

```json
{"type": "stack_result", "stack_id": 3, "cancelled": false,
 "captures": [{
   "camera_id": 0, "frames_stacked": 32, "frames_rejected": 0, "settle_frames": 4,
   "first_frame_id": 812, "last_frame_id": 843,
   "first_timestamp_us": 1203400112, "last_timestamp_us": 1206500431,
   "exposure_time": 49987, "analogue_gain": 1.0, "black_level": 4096.0, "bit_depth": 12,
   "white_fraction": 0.55, "peak_fraction": 0.71, "clipped_fraction": 0.0,
   "width": 2028, "height": 1520,
   "accumulate_ms": 14.2}]}
```

| Field | Meaning |
|---|---|
| `stack_id` | Monotonic per capture session, from `1`, reset by `start_cameras`. The images carry it as `capture_id` (§5.3). |
| `cancelled` | `true` when `stop_cameras` arrived while frames were still being collected; every camera then carries `error: "cancelled"` and only the counters. |
| `captures[]` | One per armed camera, in `camera_id` order. |
| `error` | Present only when that camera failed (settings did not settle, too many rejected frames). Its other fields are then partial, and no image follows for it. |
| `frames_stacked`, `frames_rejected`, `settle_frames` | Frames summed; summed frames thrown away because the settings changed mid-stack; frames waited out before the pinned settings arrived. |
| `first_/last_frame_id`, `first_/last_timestamp_us` | The summed span, in the same `frame_id` / timestamp space as the live stream. |
| `exposure_time`, `analogue_gain` | As libcamera reported them for the summed frames. |
| `black_level`, `bit_depth` | Subtracted black level (libcamera `SensorBlackLevels`, 16-bit scale) and the sensor mode's bit depth. |
| `white_fraction` | 99.5th percentile of the stacked image as a fraction of the range above black — how bright the board's white is. Lengthen the exposure while this is well below ~0.8. |
| `peak_fraction`, `clipped_fraction` | Brightest single sample (same scale); largest fraction of samples at full scale in any one frame. A non-zero `clipped_fraction` near the board means the exposure is too long. |
| `width`, `height` | The stacked image: half the sensor resolution (one sample per Bayer quad). |
| `accumulate_ms` | Mean summing time per frame, on the capture thread. |

**The images.** After the ack, each camera without an `error` sends its stacked image, in `camera_id` order: `frame_kind = 1`, `capture_id` = the `stack_id`, pixel format `'SF32'` (§5.5), `frame_id` / `timestamp_us` / focus fields those of the last summed frame. In a detector mode the detection block (§5.4) holds what was found, in the stacked image's own pixels — map to full-resolution sensor pixels with `b ↦ 2b + 0.5`. Delivery follows §5.9. A cancelled stack sends no image.

Only **one capture — stack or trigger — may be outstanding at a time**, from the request until its images have been sent; another `stack_capture` or `trigger_capture` meanwhile gets `error` `"A capture is already in progress: …"`.

Errors in `stack_result` (per camera): `exposure/gain did not settle …`, `exposure/gain kept changing …`.

Errors (immediate): not RUNNING, not configured with `raw`, an invalid field, named camera not running, no running cameras, `exposure_time` above a locked frame duration, a capture already in progress.

### 4.20 `get_time`

The server's clock, so a client can put frame timestamps on its own clock. Allowed for **both roles in any state**.

```json
{"cmd": "get_time", "client_t": 123456.789}
```

**Response** → `time`:
```json
{"type": "time", "monotonic_us": 5123456789, "client_t": 123456.789}
```

`monotonic_us` is the server's `CLOCK_MONOTONIC` in µs when the request was handled — the clock of every frame header's `timestamp_us` (§5.3). `client_t` is the request's own `client_t` echoed back when it is a number (any unit; omitted otherwise), so the reply can be paired with its send time.

To estimate the offset, send `get_time` at local time `t0`, receive the reply at `t1`: the server's clock read `monotonic_us` at about `(t0 + t1) / 2`, within `± (t1 − t0) / 2`. Keep the sample with the smallest round trip over a few requests — a reply queued behind frame chunks on a busy socket has a long, asymmetric round trip. A frame's `host arrival − (timestamp_us − offset)` is then its capture-to-arrival latency. That latency is from `timestamp_us`, about where the frame leaves the ISP (§5.3), so it is the server's processing and queueing plus the transport. For **exposure-to-arrival** use `sensor_timestamp_us` (frame start) with `exposure_time_us` the same way, e.g. from the first row's mid-exposure: `host arrival − (sensor_timestamp_us − exposure_time_us / 2 − offset)`.

### 4.21 Server response types (summary)

| `type` | Fields | When |
|---|---|---|
| `discovery` | `cameras[]` | Reply to `discover` |
| `state` | `state` (`"idle"` \| `"configured"` \| `"running"`), `cause`, `role`, `commander_connected`, `observer_connected` | Reply to `get_state` (`cause: "query"`); **also unsolicited** on every state transition and when the other role connects/disconnects (§3.1) |
| `status` | `message`, optionally `frames_saved`, `bytes_written`, `frames_dropped_backlog` (`stop_cameras`), `focus_fom_region` and `raw` (`configure`) | Successful command, state change |
| `frame_duration_limits` | `min`, `max`, `current` (`{min, max}` \| `null`) | Reply to `get_frame_duration_limits` |
| `lens_position_limits` | `min`, `max`, `default` (number \| `null`), `num_cameras` | Reply to `get_lens_position_limits` |
| `focus_fom_region` | `x`, `y`, `width`, `height`, `frame_width`, `frame_height`, `grid` | Reply to `get_focus_fom_region` (the same object rides on the `configure` status as `focus_fom_region`) |
| `time` | `monotonic_us`, `client_t` (echoed when numeric) | Reply to `get_time` (§4.20) |
| `stack_result` | `stack_id`, `cancelled`, `captures[]` | Asynchronous result of `stack_capture` (§4.19) — sent when every armed camera has finished, failed, or been cancelled by `stop_cameras`; the stacked images follow (§5.9) |
| `trigger_result` | `trigger_id`, `cancelled`, `captures[]` | Asynchronous ack for `trigger_capture` (§4.17) — sent when every armed camera has delivered its frame (or the trigger was cancelled by `stop_cameras`); the frames follow (§5.9) |
| `error` | `message`, optionally `code` and code-specific fields | Bad JSON, unknown command, wrong state, invalid arg, handler exception, infeasible mode (§4.6) |
| `error` (`code: "forbidden"`) | `code`, `message` | An observer sent a command reserved for the commander (§1.1). Nothing changed. |
| `error` (`code: "capture_timeout"`) | `code`, `camera_id`, `stalled_for_us`, `message`, `backlog_bytes`, `backlog_budget_bytes`, `frames_dropped_backlog` | **Unsolicited**, sent to both clients. A camera has stopped delivering frames (§7.1) |

## 5. Binary Frame Protocol

Binary messages are sent server → client while the receiving connection has at least one camera subscribed and the cameras are running, and to the commander for the captures it requested (§5.9). The commander and the observer each get their own stream — the same captured frame may go to both, under different `frame_uuid`s. Each logical frame is delivered as:

```
1 × [ChunkStartMarker ‖ ChunkHeader]        (single binary WS message)
N × [ChunkData        ‖ payload bytes]       (N binary WS messages, N = total_chunks)
```

All structs are little-endian, packed (`__attribute__((packed))`), no padding. Definitions live in `types.hpp`.

### 5.1 Chunk size

Payload chunks are **32 768 bytes** (`CHUNK_SIZE`) except the last, which carries the remainder. `total_chunks = ceil(total_size / 32768)`.

A chunked transfer that stalls longer than `CHUNK_TIMEOUT` (5 s) is cleaned up server-side.

### 5.2 `ChunkStartMarker` (8 bytes)

| Offset | Field | Type | Value |
|---|---|---|---|
| 0 | `magic` | `uint32` | `0x4348554E` (`'CHUN'`) |
| 4 | `version` | `uint32` | `9` |

### 5.3 `ChunkHeader` (88 bytes, follows the start marker in the same message)

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0 | `frame_uuid` | `uint32` | Random per-frame id; matches `ChunkData.frame_uuid` of all following data packets |
| 4 | `frame_id` | `uint32` | Monotonic capture counter from the camera |
| 8 | `camera_id` | `uint32` | Source camera index |
| 12 | `total_chunks` | `uint32` | Number of `CHNK` packets to follow. **`0` ⇒ header-only frame, no data packets** |
| 16 | `total_size` | `uint32` | Total payload bytes across all chunks. `0` in header-only mode |
| 20 | `bytes_per_line` | `uint32` | Stride of Y plane. Equals `width` on a subsampled stream (tightly packed). |
| 24 | `width` | `uint32` | Pixels — of the **streamed** frame, i.e. the decimated size when the subscription uses `subsample > 1` (§4.7) |
| 28 | `height` | `uint32` | Pixels — likewise |
| 32 | `pixel_format` | `uint32` | FourCC: `V4L2_PIX_FMT_YUV420` = `'YU12'` = `0x32315559` for live and triggered frames; `'SF32'` = `0x32334653` for a stacked image (`frame_kind = 1`, §5.5) |
| 36 | `frames_saved` | `uint32` | Saver's count for this camera at send time |
| 40 | `timestamp_us` | `uint64` | `CLOCK_MONOTONIC` µs from libcamera `FrameMetadata::timestamp / 1000`: on a Pi 5 the YUV buffer's **completion**, about where the frame leaves the ISP and reaches the server (measured within 20 µs of it) — not the exposure; see `sensor_timestamp_us`. Diff consecutive values for the same `camera_id` to compute actual inter-frame interval (real fps). `0` if unavailable. |
| 48 | `frame_duration_us` | `uint32` | Actual frame duration in µs as reported by the IPA/ISP in libcamera `FrameDuration` metadata. Reflects real per-frame cadence including any multi-camera ISP scheduling overhead. `0` if the metadata was not present. |
| 52 | `corner_block_size` | `uint32` | Size in bytes of the detection block (§5.4) that follows this header in the same WS message. `0` when no block is present. |
| 56 | `num_corner_sets` | `uint16` | Number of records packed in the detection block — `CornerSetHeader` when `detection_kind = 1`, `MarkerSetHeader` when `detection_kind = 2`. `0` when the block is absent. For `checkerboard` this is `0` or `1`; for `checkerboard2x2`, `0..4`; for `aruco` / `aruco2x2`, `0..N` markers. |
| 58 | `capture_id` | `uint16` | The `trigger_id` (`frame_kind = 2`) or `stack_id` (`frame_kind = 1`) of the request that produced the frame, low 16 bits; `0` on a live frame. Was `reserved` (always `0`) before v8. |
| 60 | `lens_position` | `float` | Focus distance the libcamera IPA actually applied to this frame, in dioptres (reciprocal metres; `0.0` = infinity). Reported per-frame in manual, auto and continuous AF — the EXIF-style focus record. **`NaN`** when libcamera reported no `LensPosition` for the frame (e.g. a sensor module with no focuser). Check with `isnan` before using; do not treat `0.0` as "unavailable". |
| 64 | `af_state` | `uint8` | libcamera `AfState` for this frame: `0`=Idle, `1`=Scanning, `2`=Focused, `3`=Failed. **`0xFF`** when no `AfState` was reported. Use to tell whether continuous/auto AF had settled (`2`) when `lens_position` was sampled. |
| 65 | `detection_kind` | `uint8` | Classifies the detection block that follows this header (and how to parse each of its `num_corner_sets` records): `0`=none (no detector ran; no block), `1`=checkerboard (records are `CornerSetHeader`, §5.4.1), `2`=aruco (records are `MarkerSetHeader`, §5.4.2). Was part of `reserved2` (always `0`) before v6, so `0` still means "no detection block". |
| 66 | `frame_kind` | `uint8` | What the frame is: `0` = a live camera frame; `1` = a stacked raw image from `stack_capture` (§4.19) — `frame_id`, `timestamp_us`, `frame_duration_us` and the focus fields are those of the last summed frame, and `bytes_per_line` is `width × 4`; `2` = a frame taken by `trigger_capture` (§4.17). Kinds `1` and `2` are capture frames (§5.9). |
| 67 | `reserved2` | `uint8` | Padding; always `0`. |
| 68 | `focus_fom` | `int32` | libcamera `FocusFoM` for this frame: the IPA's contrast figure of merit averaged over a fixed central block of the image (§4.18). Larger is sharper. It is a relative score with no unit or fixed scale — compare it between frames of the **same camera** looking at the **same scene** (e.g. across a focus sweep), not across cameras or scenes. Independent of the AF mode. **`-1`** when libcamera reported no `FocusFoM` for the frame. Header-only and subsampled frames carry it too. |
| 72 | `sensor_timestamp_us` | `uint64` | v9. libcamera `SensorTimestamp / 1000`, same `CLOCK_MONOTONIC` as `timestamp_us` and `get_time` (§4.20): the sensor's **frame start** — the end of the first row's exposure, the start of its readout. Measured on a Pi 5 (IMX519, 2328x1748 at 30 fps): 68.9 ms before `timestamp_us`, steady to ±10 µs (readout, ISP, and libcamera holding frames for its IPA). `0` when not reported, and on a stacked image. |
| 80 | `exposure_time_us` | `uint32` | v9. libcamera `ExposureTime` applied to this frame, µs; `0` when not reported (and on a stacked image). The first row's exposure spans `[sensor_timestamp_us − exposure_time_us, sensor_timestamp_us]`, so its mid-exposure is `sensor_timestamp_us − exposure_time_us / 2`; later rows are later by their readout offset (rolling shutter). |
| 84 | `reserved3` | `uint32` | Padding; always `0`. |

Clients should key reassembly on `frame_uuid` (unique per frame) rather than `frame_id` (per-camera, resets on `reset_frame_counts`).

### 5.4 Detection block (variable, present only when `num_corner_sets > 0`)

Immediately follows `ChunkHeader` in the same WebSocket message. Carries the results produced by the on-device detector in a detector process mode. The `detection_kind` field of `ChunkHeader` (offset 65) selects the per-record format:

- `detection_kind = 1` (checkerboard, §5.4.1) — records are `CornerSetHeader`.
- `detection_kind = 2` (aruco, §5.4.2) — records are `MarkerSetHeader`.

On a **capture frame** (§5.9) the block holds the process mode's detection on that frame. A triggered frame is full resolution, so its coordinates are full-frame pixels. A **stacked image**'s are in its own (half-resolution) pixels, like any streamed frame's — map to full-resolution sensor pixels with `2b + 0.5`. `flags` bit 0 is still set.

In every case the block is `num_corner_sets` records packed back-to-back, each record being a fixed header followed by `num_corners × { float x, float y }` corner coordinates. Corner coordinates are little-endian IEEE-754, `8` bytes each, in the **streamed frame's Y-plane pixel space** regardless of the saver's `*_full_res_detection` setting or 2x2 quadrant split — clients can overlay them directly on the streamed frame. For a full-resolution stream that is full-frame pixel space; on a subsampled stream (§4.7) the coordinates are divided by the factor along with the frame.

In all four detector modes the streamer only ever sends frames the on-device detector has already processed (see §5.7), so every streamed frame reflects a detection result. When detection found nothing, `num_corner_sets = 0`, `corner_block_size = 0`, and no records follow (`detection_kind` still reports which detector ran). When it found one or more, the block carries them. In the non-detector process modes no detector runs and the block is always absent (`detection_kind = 0`, `num_corner_sets = 0`).

#### 5.4.1 `CornerSetHeader` (checkerboard; `detection_kind = 1`)

One record per detected board:

```
CornerSetHeader (4 bytes)          // set 0
num_corners × { float x, float y } // set 0 corners
CornerSetHeader (4 bytes)          // set 1
num_corners × { float x, float y } // set 1 corners
…
```

`CornerSetHeader` layout (4 bytes):

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0 | `set_id` | `uint8` | `0` for `checkerboard` mode (whole frame). For `checkerboard2x2`, `row * 2 + col` (0..3), where `row` and `col` are `0` for top/left and `1` for bottom/right. |
| 1 | `flags` | `uint8` | Bit 0 set ⇒ coordinates are in full-frame Y-plane pixel space (always `1`). Other bits reserved. |
| 2 | `num_corners` | `uint16` | `= checkerboard_rows × checkerboard_cols` (e.g. `88` for the default 11×8). |

#### 5.4.2 `MarkerSetHeader` (aruco; `detection_kind = 2`)

One record per detected ArUco/AprilTag marker (`aruco` / `aruco2x2` modes; dictionary `DICT_APRILTAG_16h5`):

```
MarkerSetHeader (8 bytes)          // marker 0
4 × { float x, float y }           // marker 0 corners (32 bytes)
MarkerSetHeader (8 bytes)          // marker 1
4 × { float x, float y }           // marker 1 corners
…
```

`MarkerSetHeader` layout (8 bytes):

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0 | `marker_id` | `int32` | The detected marker's id in `DICT_APRILTAG_16h5` (0..29). |
| 4 | `quadrant` | `uint8` | `0` for `aruco` mode (whole frame). For `aruco2x2`, `row * 2 + col` (0..3) — the sub-frame the marker was detected in. The same physical marker may appear in more than one quadrant record. |
| 5 | `flags` | `uint8` | Bit 0 set ⇒ coordinates are in full-frame Y-plane pixel space (always `1`). Other bits reserved. |
| 6 | `num_corners` | `uint16` | Always `4`. |

The 4 corners follow the header in the dictionary's canonical order (clockwise from the marker's top-left). `num_corner_sets` is the number of marker records (one per detected marker), so a single physical marker contributes exactly one record in `aruco`, and up to four across quadrants in `aruco2x2`.

### 5.5 `ChunkData` (16 bytes header, followed by `chunk_size` payload bytes in the same WS message)

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0 | `magic` | `uint32` | `0x43484E4B` (`'CHNK'`) |
| 4 | `frame_uuid` | `uint32` | Must match the preceding `ChunkHeader.frame_uuid` |
| 8 | `chunk_index` | `uint32` | `0 … total_chunks-1`, delivered in order |
| 12 | `chunk_size` | `uint32` | Payload length for this chunk; `≤ CHUNK_SIZE` |
| 16 | payload | bytes | `chunk_size` bytes of YUV420 data |

Concatenating the payloads in `chunk_index` order reproduces the raw frame buffer. Format layout:

- **YUV420 (I420)** planar: `Y` plane (`bytes_per_line × height`), then `U` (`width/2 × height/2`), then `V` (`width/2 × height/2`). Total ≈ `width × height × 3 / 2`.
- **`'SF32'` (stacked image, `frame_kind = 1`)**: `width × height` little-endian float32, row-major, `bytes_per_line = width × 4` (12.3 MB at 2028×1520). One sample per 2×2 Bayer quad of the sensor: the mean of the quad's four samples over the stacked frames, minus the black level, in the sensor's left-justified 16-bit DN — linear light, black = 0, full scale = `(2^bit_depth − 1) · 2^(16 − bit_depth) − black_level`. Stack pixel `(u, v)` is centred on full-resolution pixel `(2u + 0.5, 2v + 0.5)`. Sent whole, like every capture frame (§5.9).

### 5.6 Multi-camera multiplexing

With multiple cameras streaming, the server uses round-robin scheduling. One frame is delivered atomically (its start marker + header + all `CHNK` packets in sequence) before switching to the next camera. Clients demultiplex on `camera_id`, and should still prefer `frame_uuid` for reassembly.

### 5.7 Backpressure & frame skipping

The server monitors `ws.getBufferedAmount()` with hysteresis (enter at 512 KiB, exit at 128 KiB) and throttles the per-chunk send rate via an adaptive controller. Under sustained pressure the server drops older frames rather than queueing — only the latest frame per camera is retained for transmission. `frame_id` therefore may jump; gaps are expected and not an error.

Header-only mode bypasses the payload path entirely and is unaffected by data backpressure.

Capture frames (§5.9) are never dropped this way: they queue.

Backpressure is tracked **per connection**: the commander's and the observer's sockets have separate buffers, separate hysteresis and separate rate controllers, so a slow observer link never throttles the commander.

**Detector modes.** In `checkerboard` / `checkerboard2x2` / `aruco` / `aruco2x2` an additional gate sits in front of streaming: the frame stream is fed exclusively by the best-effort detector (§4.5). Frames that arrive while the detector is busy are skipped (latest-frame-wins into the detector), and only a frame the detector has finished processing — regardless of whether anything was found — is ever eligible to send. A processed frame may still be dropped afterwards by ordinary backpressure. The net effect is that the streamed frame rate in these modes is bounded by **detector throughput**, not capture rate, so `frame_id` gaps are correspondingly larger and expected.

### 5.8 Streaming priority (commander over observer)

When both clients stream at once over a bandwidth-limited link, the commander's frames come first. The server cannot shape the network, so priority is a rule on what it is willing to **enqueue** for the observer:

> The observer's streamer hands a chunk to its socket only while the commander's connection is **clear**. The commander is clear when it is not consuming payload bandwidth — no commander connected, or no camera subscribed (or header-only mode) and no capture frames waiting (§5.9) — or when its socket shows no sign of congestion: buffered-but-unsent bytes ≤ 512 KiB (the soft limit of §5.7), its drain handler not reporting backpressure, and **no backpressure event in the last 1 s**.

While the commander is not clear the observer **withholds** new frames (nothing is fetched, so when the commander clears the observer sends the newest frame rather than a stale one — latest-wins) and **pauses mid-frame** between chunks; an observer frame that cannot complete within 5 s is abandoned (the observer's client garbage-collects the incomplete frame, exactly as for a stalled transfer). Observer chunks may still interleave with commander chunks while the commander is uncongested — the rule stops the observer from adding to a stressed link, it does not serialise the two streams.

Consequences: with the commander idle or header-only the observer is unconstrained (except by its own link); with the commander saturating the link the observer's frame rate drops toward zero and the commander sees the same delivery as it would alone. A commander whose *receiver* is slow also reads as congested, so the observer yields conservatively. Observers should use `max_fps` and `subsample` (§4.7) to keep their demand small in the first place.

### 5.9 Capture frames (`trigger_capture`, `stack_capture`)

The frames a capture produces (`frame_kind` `2` for a trigger, `1` for a stack) answer a request, so they are delivered differently from live frames:

- **To the commander only**, whether or not it is subscribed to the camera. The observer never receives them.
- **Each exactly once, in order**: they queue behind each other and go out ahead of any live frame. They are never latest-wins, never skipped for backpressure (a transfer cut short is sent again from its start under a new `frame_uuid`; the client discards the partial one as it does any stalled frame), and not paced by the subscription's `max_fps`.
- **Whole**: always full resolution, whatever the subscription's `subsample`.
- **Pixels per the request's `send_image`**, not per `set_header_only`: `send_image: false` sends the header and detection block only, even with header-only off; `true` sends the payload even with header-only on.
- **After their ack**: `trigger_result` / `stack_result` is sent before the first of its frames. Match the two by `capture_id` (= `trigger_id` / `stack_id`) and `frame_kind`; one frame follows per `captures[]` entry (for a stack, per entry without `error`).
- **Dropped only with the connection**: frames still queued when the commander disconnects are discarded. `stop_cameras` does not drop them.

A capture is outstanding from its request until its last frame has been sent, and only one may be outstanding at a time (§4.17, §4.19). While it is, the commander counts as busy for streaming priority (§5.8).

## 6. Typical Session

```text
client → {"cmd":"discover"}
server → {"type":"discovery","cameras":[{"id":0,"type":"imx519"},{"id":1,"type":"imx519"}]}

client → {"cmd":"configure","params":{"width":2328,"height":1748}}
server → {"type":"status","message":"Configured: 2328x1748 YUV420","focus_fom_region":{"x":580,"y":436,"width":1160,"height":872,...}}

client → {"cmd":"set_process_mode","mode":"batch","params":{"output_dir":"/data/run1","batch_size":20}}
server → {"type":"status","message":"Process mode configured: batch"}

client → {"cmd":"start_cameras"}
server → {"type":"status","message":"All cameras started successfully"}

client → {"cmd":"start_stream","camera_id":0}
server → {"type":"status","message":"Started streaming camera 0"}
server → <binary: CHUN + header (frame_uuid=A)>
server → <binary: CHNK chunk 0/…>
server → <binary: CHNK chunk 1/…>
...

client → {"cmd":"stop_cameras"}
server → {"type":"status","message":"All cameras stopped","frames_saved":3200,"bytes_written":19327352832}

client → {"cmd":"unconfigure"}
server → {"type":"status","message":"Unconfigured: returned to IDLE"}
```

A calibration rig taking a triggered frame on each pose, in a detector mode (frames detected, nothing saved):

```text
client → {"cmd":"set_process_mode","mode":"checkerboard","params":{"save_frames":false}}
client → {"cmd":"start_cameras"}
   ... the arm moves and stops ...
client → {"cmd":"trigger_capture","camera_id":0,"send_image":false}
server → {"type":"trigger_result","trigger_id":1,"cancelled":false,"captures":[{"camera_id":0,"frame_id":412}]}
   ... the arm may move on now ...
server → <binary: CHUN + header (frame_kind=2, capture_id=1, frame_id=412, total_chunks=0) + detection block>
```

An observer (connected to `/observer`) alongside that commander:

```text
observer → {"cmd":"discover"}
server   → {"type":"discovery","cameras":[{"id":0,"type":"imx519"},{"id":1,"type":"imx519"}]}
observer → {"cmd":"get_state"}
server   → {"type":"state","state":"idle","cause":"query","role":"observer","commander_connected":true,"observer_connected":true}
observer → {"cmd":"start_stream","camera_id":0,"subsample":2,"max_fps":5}
server   → {"type":"status","message":"Started streaming camera 0 (subsample 2) (max 5 fps) - subscribed; frames will flow once the cameras are running"}
   ... commander configures and starts the cameras ...
server   → {"type":"state","state":"configured","cause":"configure","role":"observer",...}
server   → {"type":"state","state":"running","cause":"start_cameras","role":"observer",...}
server   → <binary: CHUN + header (width/height halved, frame_uuid=B)>
server   → <binary: CHNK ...>
   ... commander stops the cameras: frames pause, the subscription stays ...
server   → {"type":"state","state":"configured","cause":"stop_cameras","role":"observer",...}
   ... commander starts them again: frames resume without a new start_stream ...
observer → {"cmd":"configure","params":{}}
server   → {"type":"error","code":"forbidden","message":"Command 'configure' is not permitted for an observer client (read-only); only the commander may issue it"}
```

## 7. Error Conditions

| Cause | Response |
|---|---|
| Malformed JSON | `error` with `"JSON parse error: …"` |
| Unknown `cmd` | `error` with `"Unknown command: …"` |
| Wrong state for command | `error`, state unchanged |
| Unknown `camera_id` | `error` |
| Invalid `process_mode` value | `error` |
| `set_process_mode` with `trigger` or `stack` (removed in v8) | `error` (`"Invalid process mode: …"`) |
| `trigger_capture` / `stack_capture` while a capture is in progress | `error` (`"A capture is already in progress: …"`), nothing armed |
| `stack_capture` without `configure` `raw: true` | `error`, nothing armed |
| A stack's pinned exposure/gain never shows in the metadata | that camera's `stack_result` entry carries `error` (§4.19) |
| Binary frame sent by client | `error` (`"Only text messages are accepted for commands"`) |
| Observer sends a commander-only command (§1.1) | `error` with `code: "forbidden"`, state unchanged |
| Invalid `start_stream` option (`subsample` not 1/2/4/8, `max_fps` < 0) | `error` |
| Second connection in a role whose slot is taken | HTTP `503` at upgrade (never becomes a WebSocket); the other role's slot is unaffected |
| Mode cannot keep up with the camera | `error` at `start_cameras`, state stays **CONFIGURED** (§4.6) |
| A camera stops delivering frames | **unsolicited** `error` with `code: "capture_timeout"` (§7.1) |

### 7.1 Capture timeouts

Everything else in this section is a reply to something the client sent. This
one is not: the server pushes it whenever a camera stops delivering frames.

libcamera's Raspberry Pi pipeline handler gives up on a stalled frontend after
its camera timeout — by default 5x the frame duration, floored at 1 s; this
server sets it to **10 s** (below) — logging:

```
WARN  V4L2 /dev/video4[19:cap]: Dequeue timer of 2495000.00us has expired!
ERROR RPI  Camera frontend has timed out!
```

After that, `requestCompleted` is **never called again for the life of that
camera**. libcamera surfaces nothing to the application, so the only evidence is
the absence of frames — which is why an unguarded server presents this as an
indefinite hang on a perfectly healthy WebSocket rather than as a failure.

A watchdog therefore polls every camera and reports one error per failure once a
camera has been silent for **10x its cadence, never less than 3 s**. The cadence
is the slowest of the observed inter-frame interval, the locked
`FrameDurationLimits`, and any manual `ExposureTime` — so deliberately dropping
to a slow frame rate never reads as a stall.

The 1 s default is checked on libcamera's own thread after that thread's
handlers, the server's frame callback among them, so a single callback that
stalls past it (a page fault waiting on memory reclaim on a swapping 1 GB Pi)
kills a perfectly healthy camera. The server therefore starts libcamera with a
10 s camera timeout (`camera_timeout_value_ms`, unless `LIBCAMERA_RPI_CONFIG_FILE`
is already set), and this error usually fires **before** libcamera gives up: a
stall that recovers within 10 s is followed by frames again, and the error
needs no action. Frames still missing 10 s in are gone for good. The fixed
timeout also means a locked `frame_duration` above 10 s trips libcamera's
watchdog.

```json
{
  "type": "error",
  "code": "capture_timeout",
  "camera_id": 0,
  "stalled_for_us": 5712345,
  "message": "Camera 0 has delivered no frame for 5.7 s. The usual cause is ...",
  "backlog_bytes": 304611328,
  "backlog_budget_bytes": 320233472,
  "frames_dropped_backlog": 17
}
```

The error is pushed to **both** clients: the commander is the one that can
recover, and an observer should show the outage rather than a frozen picture.

**Recovery is not automatic**: issue `stop_cameras` then `start_cameras` to
rebuild the pipeline. Reconfiguring is not required, and the camera is left in
its normal **RUNNING** lifecycle state precisely so that path stays open — the
report is a latch, not a state transition.

The latch clears on the next delivered frame, so each stall *episode* is
reported once. A real frontend timeout therefore yields exactly one error (no
frame ever arrives to clear it); a transient stall that recovers on its own
yields one error and then resumes, and may be reported again if it recurs.

The three backlog fields are included because memory exhaustion is the most
common cause on a small-memory host — `backlog_bytes` at the budget with a
non-zero drop count points at the mode's resource demands (§4.5.1) rather than
at the sensor or its cable.

## 8. Versioning

The binary protocol version is carried in `ChunkStartMarker.version` (currently `9`). Clients should reject frames whose `magic` or `version` they don't recognize. There is no explicit version field for the JSON control protocol — backward-incompatible changes will bump the binary version and be documented here.

### Version history

| Version | Change |
|---|---|
| `2` | Baseline: `ChunkHeader` 40 bytes, `ChunkStartMarker` 8 bytes |
| `3` | `ChunkHeader` extended to 52 bytes: added `timestamp_us` (uint64, offset 40) and `frame_duration_us` (uint32, offset 48). `get_frame_duration_limits` response gains `num_cameras` field. |
| `4` | `ChunkHeader` extended to 60 bytes: added `corner_block_size` (uint32, offset 52), `num_corner_sets` (uint16, offset 56), `reserved` (uint16, offset 58). New variable-size `CornerBlock` may follow the header in the same WS message when the save mode is `checkerboard` or `checkerboard2x2` and detection found at least one board on that frame. |
| `5` | `ChunkHeader` extended to 68 bytes: added per-frame focus metadata `lens_position` (float, offset 60; dioptres, `NaN` if unavailable) and `af_state` (uint8, offset 64; libcamera `AfState`, `0xFF` if unavailable), plus `reserved2` (uint8[3], offset 65). Populated from libcamera `LensPosition` / `AfState` request metadata for every frame in manual, auto and continuous AF. Companion text command `get_lens_position_limits` / `lens_position_limits` response added (§4.16) to expose the hardware `LensPosition` range; text-only, no binary change. |
| `6` | `ChunkHeader` stays 68 bytes: the first `reserved2` byte (offset 65) became `detection_kind` (uint8: 0=none, 1=checkerboard, 2=aruco), with `reserved2` shrinking to uint8[2] at offset 66. New `aruco` / `aruco2x2` save modes added (§4.5); when active, the detection block that follows the header uses the new `MarkerSetHeader` record layout (§5.4.2), carrying each marker's `id` (`int32`) and 4 corners. The checkerboard block format (§5.4.1) is unchanged. Old (`detection_kind = 0`) still means "no detection block". |
| `6` (control-protocol only) | New `trigger` process mode plus the `trigger_capture` command and its asynchronous `trigger_result` response (§4.17), and the `trigger_skip_frames` param on `set_process_mode`. Text-only: the binary `ChunkHeader` and detection-block formats are unchanged, so `version` stays `6`. |
| `6` (control-protocol only) | Resource guards added. `set_process_mode` gains `backlog_max_bytes`, `disk_write_bytes_per_sec` and `allow_overcommit` (§4.5.1); `start_cameras` may now refuse an infeasible mode (§4.6); the `stop_cameras` status gains `frames_dropped_backlog` (§4.9); and a new **unsolicited** `error` with `code: "capture_timeout"` reports a camera that has stopped delivering frames (§7.1) — the first server-initiated message that is not a reply or a binary frame. Text-only; `version` stays `6`. |
| `6` (control-protocol only) | **Client roles.** The single client slot became one **commander** (read-write, path `/`) plus one **observer** (read-only, path `/observer`) slot (§1.1); observer write commands fail with `code: "forbidden"`. `state` replies gained `cause`, `role`, `commander_connected`, `observer_connected`, and `state` is now also **pushed** on every transition and on the other role's connect/disconnect (§3.1). `start_stream` gained per-camera `max_fps` and `subsample` options (§4.7) and, for observers, works in any state with a subscription that persists across `stop_cameras`/`start_cameras`; `set_header_only` and backpressure became per connection. Commander-over-observer streaming priority defined (§5.8). On a subsampled stream the header geometry and detection coordinates describe the decimated frame. Binary layout unchanged, so `version` stays `6`. |
| `6` (control-protocol only) | Command `set_save_mode` renamed to `set_process_mode`; status text is now `"Process mode configured: <mode>"` and the invalid-mode error is `Invalid process_mode value` (§4.5). New optional `save_frames` param (default `true`): setting it `false` runs the detector and streams its side-products while writing no frames to disk. `mode` values, the binary `ChunkHeader` (incl. its `frames_saved` field), and the detection block format are all unchanged, so `version` stays `6`. |
| `7` (stacking) | **Raw frame stacking.** `configure` gains `raw` and its reply a `raw` object (§4.3); new `stack_capture` command and asynchronous `stack_result` (§4.19); new `stack` process mode and its `stack_detect` param (§4.5), in which streams carry stacked images; `ChunkHeader` byte 66 (formerly `reserved2[0]`, always `0`) became `frame_kind` (`1` = stacked image) and a stacked image uses pixel format `'SF32'` (§5.5). Layout and size unchanged and a client sees `frame_kind = 1` only in the `stack` mode it asked for, so `version` stays `7`. |
| `7` | `ChunkHeader` extended to 72 bytes: added `focus_fom` (int32, offset 68), the per-frame libcamera `FocusFoM` (`-1` if unavailable). New command `get_focus_fom_region` / `focus_fom_region` response (§4.18), observer-allowed, reports the fixed image region the IPA averages into it; the `configure` status carries the same object as `focus_fom_region` (§4.3). |
| `8` | **Captures are commands, not modes.** The `trigger` and `stack` process modes are removed, with `trigger_skip_frames` and `stack_detect`; process modes are post-processing only (§4.5). `trigger_capture` and `stack_capture` run in any mode, apply the mode's detection, save nothing, and send their frames to the commander (§5.9): queued, never latest-wins, ahead of live frames. Both take `send_image` (default `true`), independent of header-only. `trigger_capture` validates its fields and caps `skip_frames` at 100; `trigger_result` drops `filename`. `stack_capture` drops `detect`, `subpix_window`, `save_image` and `output_dir` (ignored if sent); `stack_result` drops `detect`, `sets`, `detect_ms` and `filename` (detection rides on the frame) and is sent before detection. One capture of either kind at a time. `ChunkHeader` keeps 72 bytes: `reserved` (offset 58) became `capture_id`, `frame_kind = 2` marks a triggered frame, and a stacked image's `frame_id` is now its last summed frame (was the `stack_id`). |
| `9` | `ChunkHeader` extended to 88 bytes: added `sensor_timestamp_us` (uint64, offset 72; libcamera `SensorTimestamp`, the sensor's frame start), `exposure_time_us` (uint32, offset 80; libcamera `ExposureTime`) and `reserved3` (uint32, offset 84), so a client can tell when a frame was exposed, not only when the server got it. New command `get_time` / `time` reply (§4.20): the server's `CLOCK_MONOTONIC`, the clock of both timestamps, for a client to put them on its own clock. `configure` takes `output_width` / `output_height` / `color_space` and replies with `output` (§4.3). |
