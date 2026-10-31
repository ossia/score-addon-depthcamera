#include "DepthCameraStream.hpp"

#include <cstring>

#include <DepthCamera/DepthCameraSettings.hpp>


extern "C" {
#include <libavutil/imgutils.h>
}

#include <QDebug>

#include <algorithm>
#include <chrono>
#include <string>
#include <utility>

namespace Gfx::DepthCamera
{
namespace
{
constexpr std::size_t max_queued_frames = 16;
/// Lower than the image bound: each queued cloud pins a buffer inside the
/// backend's own pool, and a coloured cloud is tens of megabytes.
constexpr std::size_t max_queued_pointclouds = 3;

AVPixelFormat to_av_format(int fmt)
{
  switch(fmt)
  {
    case DEPTHCAM_FMT_RGB24:
      return AV_PIX_FMT_RGB24;
    case DEPTHCAM_FMT_BGR24:
      return AV_PIX_FMT_BGR24;
    case DEPTHCAM_FMT_RGBA:
      return AV_PIX_FMT_RGBA;
    case DEPTHCAM_FMT_BGRA:
      return AV_PIX_FMT_BGRA;
    case DEPTHCAM_FMT_RGB0:
      return AV_PIX_FMT_RGB0;
    case DEPTHCAM_FMT_BGR0:
      return AV_PIX_FMT_BGR0;
    case DEPTHCAM_FMT_GRAY8:
      return AV_PIX_FMT_GRAY8;
    case DEPTHCAM_FMT_GRAY16:
      return AV_PIX_FMT_GRAY16LE;
    case DEPTHCAM_FMT_GRAYF32:
      return AV_PIX_FMT_GRAYF32LE;
    case DEPTHCAM_FMT_YUYV422:
      return AV_PIX_FMT_YUYV422;
    case DEPTHCAM_FMT_UYVY422:
      return AV_PIX_FMT_UYVY422;
    case DEPTHCAM_FMT_NV12:
      return AV_PIX_FMT_NV12;
    case DEPTHCAM_FMT_YUV420P:
    case DEPTHCAM_FMT_YV12:
      return AV_PIX_FMT_YUV420P;
    default:
      // Compressed and point-cloud formats are handled separately.
      return AV_PIX_FMT_NONE;
  }
}

AVCodecID to_codec_id(int fmt)
{
  switch(fmt)
  {
    case DEPTHCAM_FMT_MJPEG:
      return AV_CODEC_ID_MJPEG;
    case DEPTHCAM_FMT_H264:
      return AV_CODEC_ID_H264;
    case DEPTHCAM_FMT_H265:
      return AV_CODEC_ID_H265;
    default:
      return AV_CODEC_ID_NONE;
  }
}

/// Hands a backend buffer back when libav is done with it. `owner` is the
/// backend's own opaque pointer, so nothing is copied on the way in.
struct BackendBufferHolder
{
  void* owner{};
  void (*release)(void*){};
};

void release_backend_buffer(void* opaque, uint8_t*)
{
  auto* h = static_cast<BackendBufferHolder*>(opaque);
  if(h->release)
    h->release(h->owner);
  delete h;
}

/// Wrap a backend-owned buffer in an AVFrame without copying it.
bool wrap_borrowed(AVFrame& frame, const depthcam_frame& f)
{
  auto* holder = new BackendBufferHolder{f.owner, f.release};
  frame.buf[0] = av_buffer_create(
      const_cast<uint8_t*>(static_cast<const uint8_t*>(f.data)), f.bytes,
      &release_backend_buffer, holder, AV_BUFFER_FLAG_READONLY);
  if(!frame.buf[0])
  {
    delete holder;
    return false;
  }
  frame.data[0] = frame.buf[0]->data;
  return true;
}

/// Lays the planes of a borrowed buffer out from the backend's row stride.
/// Chroma rows are assumed to scale with the luma row, as in I420 and NV12.
bool layout_planes(AVFrame& frame, const depthcam_frame& f)
{
  const auto fmt = AVPixelFormat(frame.format);
  int lines[4]{};
  if(av_image_fill_linesizes(lines, fmt, f.width) < 0 || lines[0] <= 0)
    return false;
  if(f.stride > 0 && f.stride != lines[0])
  {
    if(f.stride < lines[0])
      return false;
    for(int i = 1; i < 4; i++)
      lines[i] = int(int64_t(lines[i]) * f.stride / lines[0]);
    lines[0] = f.stride;
  }

  ptrdiff_t lines64[4];
  for(int i = 0; i < 4; i++)
    lines64[i] = lines[i];
  size_t sizes[4]{};
  if(av_image_fill_plane_sizes(sizes, fmt, f.height, lines64) < 0)
    return false;
  if(sizes[0] + sizes[1] + sizes[2] + sizes[3] > f.bytes)
    return false;

  if(av_image_fill_pointers(frame.data, fmt, f.height, frame.data[0], lines) < 0)
    return false;
  for(int i = 0; i < 4; i++)
    frame.linesize[i] = lines[i];

  if(f.format == DEPTHCAM_FMT_YV12)
    std::swap(frame.data[1], frame.data[2]);
  return true;
}
}

InputStream::InputStream(
    const depthcam_backend_v1* backend, const QString& uri,
    const DepthCameraSettings& settings) noexcept
    : m_backend{backend}
{
  if(!m_backend || !m_backend->open)
    return;

  depthcam_open_config cfg{};
  if(settings.rgb)
    cfg.streams |= DEPTHCAM_STREAM_COLOR;
  if(settings.ir)
    cfg.streams |= DEPTHCAM_STREAM_IR;
  // The GPU outputs are all computed from depth.
  if(settings.depth || settings.positions || settings.normals || settings.mesh)
    cfg.streams |= DEPTHCAM_STREAM_DEPTH;
  if(settings.pointcloud)
    cfg.streams |= DEPTHCAM_STREAM_POINTCLOUD;
  if(settings.imu)
    cfg.streams |= DEPTHCAM_STREAM_IMU;

  cfg.color_width = settings.colorWidth;
  cfg.color_height = settings.colorHeight;
  cfg.color_fps = settings.colorFps;
  cfg.ir_width = settings.irWidth;
  cfg.ir_height = settings.irHeight;
  cfg.ir_fps = settings.irFps;
  cfg.depth_width = settings.depthWidth;
  cfg.depth_height = settings.depthHeight;
  cfg.depth_fps = settings.depthFps;
  cfg.color_pointcloud = settings.colorPointcloud ? 1 : 0;

  switch(settings.align)
  {
    case DepthCameraSettings::AlignMode::DepthToColor:
      cfg.align = DEPTHCAM_ALIGN_DEPTH_TO_COLOR;
      break;
    case DepthCameraSettings::AlignMode::ColorToDepth:
      cfg.align = DEPTHCAM_ALIGN_COLOR_TO_DEPTH;
      break;
    default:
      cfg.align = DEPTHCAM_ALIGN_NONE;
      break;
  }

  m_requested = cfg.streams & ~uint32_t(DEPTHCAM_STREAM_IMU);

  const auto u = uri.toUtf8();
  m_device = m_backend->open(u.constData(), &cfg);
  if(!m_device)
  {
    const char* err = m_backend->last_error ? m_backend->last_error() : nullptr;
    qDebug() << "[depthcam] could not open" << uri << ":"
             << (err ? err : "no reason given");
    return;
  }

  m_canRestart = !(detailsFlags() & DEPTHCAM_DETAILS_CANNOT_RESTART);
  try
  {
    m_worker = std::thread{[this] { runWorker(); }};
  }
  catch(...)
  {
    qWarning() << "[depthcam] no thread to recover the camera with";
  }
}

InputStream::~InputStream() noexcept
{
  close();
  releaseCodecs();
}

uint32_t InputStream::activeStreams() const noexcept
{
  if(!m_device || !m_backend)
    return 0;
  if(!m_backend->active_streams)
    return ~0u; // a backend that does not say is taken at its word
  return m_backend->active_streams(m_device);
}

uint32_t InputStream::detailsFlags() const noexcept
{
  if(!m_backend->get_details)
    return 0;
  depthcam_device_details d{};
  d.struct_size = sizeof(d);
  return m_backend->get_details(m_device, &d) ? d.flags : 0;
}

void InputStream::close() noexcept
{
  {
    std::lock_guard l{m_worker_mutex};
    m_intent.fetch_add(1, std::memory_order_acq_rel);
    m_shutdown = true;
    m_job.reset();
  }
  m_worker_cv.notify_all();
  if(m_worker.joinable())
    m_worker.join();

  std::lock_guard lifecycle{m_lifecycle};
  m_closed = true;
  stopLocked();
  if(m_device && m_backend && m_backend->close)
    m_backend->close(m_device);
  m_device = nullptr;
}

void InputStream::setStartGate(std::shared_future<void> gate) noexcept
{
  m_startGate = std::move(gate);
}

static bool depthcamTrace()
{
  static const bool t = qEnvironmentVariableIsSet("SCORE_DEPTHCAM_TRACE");
  return t;
}

static int64_t steadyMs() noexcept
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void InputStream::addConsumer(StreamOutput& out, int delta) noexcept
{
  const int before = out.consumers.fetch_add(delta, std::memory_order_acq_rel);
  const int after = before + delta;
  if(before <= 0 && after > 0)
    out.demanded_since_ms.store(steadyMs(), std::memory_order_release);
  else if(before > 0 && after <= 0)
    out.demanded_since_ms.store(0, std::memory_order_release);
  if(depthcamTrace())
    qDebug() << "[depthcam-trace] consumers of stream" << out.stream << before << "->"
             << after;
  if((before > 0) != (after > 0))
    pushDemand();
}

uint32_t InputStream::demand() const noexcept
{
  uint32_t d = DEPTHCAM_STREAM_IMU;
  for(const StreamOutput* o : {&m_rgb, &m_depth, &m_ir, &m_pcl})
    if(o->consumers.load(std::memory_order_acquire) > 0)
      d |= o->stream;
  return d;
}

void InputStream::pushDemand() noexcept
{
  if(depthcamTrace())
    qDebug() << "[depthcam-trace] demand" << demand() << "running"
             << m_running.load(std::memory_order_acquire);
  if(m_device && m_backend && m_backend->set_stream_demand
     && m_running.load(std::memory_order_acquire))
    m_backend->set_stream_demand(m_device, demand());
}

namespace
{
constexpr int start_attempts = 8;

std::chrono::milliseconds startBackoff(int attempt) noexcept
{
  return std::chrono::milliseconds(attempt > 0 ? std::min(2000, 250 << (attempt - 1)) : 0);
}
}

bool InputStream::start() noexcept
{
  std::lock_guard lifecycle{m_lifecycle};
  if(m_closed || !m_device || !m_backend || !m_backend->start)
    return false;
  if(m_running.load(std::memory_order_acquire))
    return true;

  // The saved control values first; see setStartGate. Bounded, so a camera
  // that hangs on a write cannot keep the document from running.
  if(m_startGate.valid())
  {
    if(m_startGate.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
      qDebug() << "[depthcam] restoring the saved controls is taking long; starting anyway";
    m_startGate = {};
  }

  m_restarts.store(0, std::memory_order_release);
  const uint64_t intent = m_intent.load(std::memory_order_acquire);
  if(attemptStart(0, false) == Attempt::Started)
    return true;

  // A camera released by another process a moment ago can refuse to start
  // (librealsense: "failed to set power state") for several seconds.
  post({.intent = intent, .firstAttempt = 1});
  return false;
}

InputStream::Attempt InputStream::attemptStart(int attempt, bool acceptFallback) noexcept
{
  for(StreamOutput* o : {&m_rgb, &m_depth, &m_ir, &m_pcl})
  {
    o->stats = {};
    o->first_device_ns = 0;
    o->first_host_ns = 0;
    o->last_device_ns = 0;
    o->last_frame_ms.store(0, std::memory_order_relaxed);
  }
  m_lastFrameMs.store(0, std::memory_order_relaxed);
  m_seen.store(0, std::memory_order_release);
  m_started.store(false, std::memory_order_release);
  m_stopVotes.store(0, std::memory_order_relaxed);
  m_running.store(true, std::memory_order_release);

  const bool ok = m_backend->start(m_device, &InputStream::onFrameThunk, this);
  const char* e = m_backend->last_error ? m_backend->last_error() : nullptr;
  const std::string err = e ? e : "";
  if(!ok)
  {
    m_running.store(false, std::memory_order_release);
    qWarning() << "[depthcam] could not start streaming, attempt" << attempt + 1 << ":"
               << (err.empty() ? "no reason given" : err.c_str());
    return Attempt::Failed;
  }

  if(detailsFlags() & DEPTHCAM_DETAILS_STARTED_ON_DEFAULTS)
  {
    qWarning() << "[depthcam] started on the camera's default configuration, attempt"
               << attempt + 1 << ":" << err.c_str();
    if(!acceptFallback && m_backend->stop)
    {
      stopLocked();
      return Attempt::Fallback;
    }
  }

  m_active.store(activeStreams(), std::memory_order_release);
  m_startedAtMs.store(steadyMs(), std::memory_order_release);
  m_started.store(true, std::memory_order_release);
  pushDemand();
  return Attempt::Started;
}

void InputStream::stop() noexcept
{
  {
    std::lock_guard l{m_worker_mutex};
    m_intent.fetch_add(1, std::memory_order_acq_rel);
    m_job.reset();
  }
  m_worker_cv.notify_all();

  std::lock_guard lifecycle{m_lifecycle};
  stopLocked();
}

std::optional<uint64_t> InputStream::pause() noexcept
{
  std::lock_guard lifecycle{m_lifecycle};
  if(!m_running.load(std::memory_order_acquire))
    return {};
  uint64_t ticket{};
  {
    std::lock_guard l{m_worker_mutex};
    ticket = m_intent.fetch_add(1, std::memory_order_acq_rel) + 1;
    m_job.reset();
  }
  m_worker_cv.notify_all();
  stopLocked();
  return ticket;
}

bool InputStream::resume(uint64_t ticket) noexcept
{
  std::lock_guard lifecycle{m_lifecycle};
  if(m_intent.load(std::memory_order_acquire) != ticket)
    return false;
  start();
  return true;
}

void InputStream::stopLocked() noexcept
{
  m_started.store(false, std::memory_order_release);
  if(!m_running.exchange(false, std::memory_order_acq_rel))
    return;

  if(m_backend && m_backend->stop && m_device)
    m_backend->stop(m_device);

  m_rgb.queue.drain();
  m_ir.queue.drain();
  m_depth.queue.drain();
  m_pcl.queue.drain();
}

bool InputStream::post(Job job) noexcept
{
  {
    std::lock_guard l{m_worker_mutex};
    if(m_shutdown || !m_worker.joinable()
       || job.intent != m_intent.load(std::memory_order_acquire))
      return false;
    m_job = job;
  }
  m_worker_cv.notify_all();
  return true;
}

void InputStream::runWorker() noexcept
{
  std::unique_lock l{m_worker_mutex};
  for(;;)
  {
    m_worker_cv.wait(l, [this] { return m_shutdown || m_job.has_value(); });
    if(m_shutdown)
      return;
    const Job job = *m_job;
    m_job.reset();
    l.unlock();
    runJob(job);
    l.lock();
  }
}

bool InputStream::sleepFor(std::chrono::milliseconds d, uint64_t intent) noexcept
{
  std::unique_lock l{m_worker_mutex};
  return !m_worker_cv.wait_for(l, d, [&] {
    return m_shutdown || m_intent.load(std::memory_order_acquire) != intent;
  });
}

void InputStream::runJob(const Job& job) noexcept
{
  const auto current = [&] {
    return !m_closed && m_intent.load(std::memory_order_acquire) == job.intent;
  };

  if(job.restart)
  {
    {
      std::lock_guard lifecycle{m_lifecycle};
      if(!current() || !m_running.load(std::memory_order_acquire))
        return;
      qWarning() << "[depthcam] a consumed stream gets no frame; restarting the camera"
                 << "(" << m_restarts.load(std::memory_order_acquire) << "/ 3 )";
      stopLocked();
    }
    if(!sleepFor(std::chrono::milliseconds(500), job.intent))
      return;
  }

  for(int attempt = job.firstAttempt; attempt < start_attempts; attempt++)
  {
    if(!sleepFor(startBackoff(attempt), job.intent))
      return;
    Attempt r{};
    {
      std::lock_guard lifecycle{m_lifecycle};
      if(!current() || m_running.load(std::memory_order_acquire))
        return;
      r = attemptStart(attempt, attempt + 1 == start_attempts);
    }
    if(r == Attempt::Started)
    {
      notifyRestarted();
      return;
    }
  }
  qWarning() << "[depthcam] the camera did not start after" << start_attempts
             << "attempts";
}

void InputStream::notifyRestarted() noexcept
{
  std::lock_guard l{m_restarted_mutex};
  if(m_restarted_cb)
    m_restarted_cb();
}

void InputStream::setRestartedCallback(std::function<void()> cb) noexcept
{
  std::lock_guard l{m_restarted_mutex};
  m_restarted_cb = std::move(cb);
}

void InputStream::noteFirstFrame(const depthcam_frame& f) noexcept
{
  if(depthcamTrace())
    qDebug() << "[depthcam-trace] first frame of stream" << f.stream << f.width << "x"
             << f.height << "format" << f.format;
}

void InputStream::checkHealth(const std::shared_ptr<InputStream>& self) noexcept
{
  if(!self || !self->m_canRestart || !self->m_started.load(std::memory_order_acquire))
    return;
  if(self->m_restarts.load(std::memory_order_acquire) >= 3)
    return;
  const int64_t now = steadyMs();
  const int64_t started = self->m_startedAtMs.load(std::memory_order_acquire);
  if(now - started < 3000)
    return;

  // Nothing at all comes: a pause of the camera, not one stream missing.
  if(now - self->m_lastFrameMs.load(std::memory_order_acquire) > 1000)
    return;
  const uint32_t judged
      = self->m_requested & self->m_active.load(std::memory_order_acquire);
  bool missing = false;
  for(const StreamOutput* o : {&self->m_rgb, &self->m_ir, &self->m_depth})
  {
    if(!(judged & o->stream) || o->consumers.load(std::memory_order_acquire) <= 0)
      continue;
    const int64_t since = std::max(
        {started, o->demanded_since_ms.load(std::memory_order_acquire),
         o->last_frame_ms.load(std::memory_order_acquire)});
    if(now - since >= 3000)
      missing = true;
  }
  if(!missing)
    return;

  // Every node calls this once per frame; one restart per stop.
  if(!self->m_started.exchange(false, std::memory_order_acq_rel))
    return;
  self->m_restarts.fetch_add(1, std::memory_order_acq_rel);
  const uint64_t intent = self->m_intent.load(std::memory_order_acquire);
  self->post({.intent = intent, .firstAttempt = 0, .restart = true});
}

void InputStream::requestStop() noexcept
{
  if(m_stopVotes.fetch_add(1) + 1 >= m_extractors.load())
    stop();
}

void InputStream::onFrameThunk(const depthcam_frame* f, void* user)
{
  if(f && user)
    static_cast<InputStream*>(user)->onFrame(*f);
}

void InputStream::onFrame(const depthcam_frame& f)
{
  if(!m_running.load(std::memory_order_acquire) || !f.data || f.bytes == 0)
  {
    if(f.release)
      f.release(f.owner);
    return;
  }
  const int64_t now = steadyMs();
  m_lastFrameMs.store(now, std::memory_order_release);
  for(StreamOutput* o : {&m_rgb, &m_depth, &m_ir, &m_pcl})
    if(o->stream == f.stream)
      o->last_frame_ms.store(now, std::memory_order_release);
  if(!(m_seen.fetch_or(f.stream, std::memory_order_acq_rel) & f.stream))
    noteFirstFrame(f);

  switch(f.stream)
  {
    case DEPTHCAM_STREAM_COLOR:
      handleImage(m_rgb, f);
      break;
    case DEPTHCAM_STREAM_IR:
      handleImage(m_ir, f);
      break;
    case DEPTHCAM_STREAM_DEPTH:
      if(f.depth_unit_mm > 0.f)
      {
        depth_unit_mm.store(f.depth_unit_mm, std::memory_order_relaxed);
        m_depth.unit_mm.store(f.depth_unit_mm, std::memory_order_relaxed);
      }
      handleImage(m_depth, f);
      break;
    case DEPTHCAM_STREAM_POINTCLOUD:
      handlePointCloud(f);
      break;
    case DEPTHCAM_STREAM_IMU:
      handleImu(f);
      break;
    default:
      // Unknown stream: still hand the buffer back.
      if(f.release)
        f.release(f.owner);
      break;
  }
}

void InputStream::setImuCallback(imu_callback cb) noexcept
{
  std::lock_guard lock{m_imu_mutex};
  m_imu_cb = std::move(cb);
}

void InputStream::setStatsCallback(stats_callback cb) noexcept
{
  std::lock_guard lock{m_stats_mutex};
  m_stats_cb = std::move(cb);
}

void InputStream::stamp(StreamOutput& out, const depthcam_frame& f, AVFrame* av) noexcept
{
  const int64_t host_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                              std::chrono::steady_clock::now().time_since_epoch())
                              .count();
  auto& st = out.stats;
  if(st.frames == 0)
  {
    out.first_device_ns = f.timestamp_ns;
    out.first_host_ns = host_ns;
  }
  else if(f.timestamp_ns > out.last_device_ns && out.last_device_ns > 0)
  {
    st.interval_ms = double(f.timestamp_ns - out.last_device_ns) * 1e-6;
    // Smoothed over about ten frames: a frame rate, not a jitter meter.
    const double inst = 1000. / st.interval_ms;
    st.fps = st.fps > 0 ? st.fps + (inst - st.fps) * 0.1 : inst;
    out.fps.store(st.fps, std::memory_order_relaxed);
  }
  st.frames++;
  out.last_device_ns = f.timestamp_ns;
  st.device_time_ms = f.timestamp_ns >= out.first_device_ns
                          ? double(f.timestamp_ns - out.first_device_ns) * 1e-6
                          : 0.;
  st.host_time_ms = double(host_ns - out.first_host_ns) * 1e-6;

  if(av)
  {
    // Capture time on the device clock, and arrival on the host's, carried by
    // the frame through the graph.
    av->pts = int64_t(f.timestamp_ns);
    av->best_effort_timestamp = host_ns;
  }

  std::lock_guard lock{m_stats_mutex};
  if(m_stats_cb)
    m_stats_cb(out, st);
}

void InputStream::handleImu(const depthcam_frame& f)
{
  // Not queued like the image streams: an inertial sample is 32 bytes and is
  // only interesting while it is current. Queuing would add latency to the one
  // stream here where latency is the whole point, and a listener that fell
  // behind would then be fed history.
  if(f.format == DEPTHCAM_FMT_IMU && f.bytes >= sizeof(depthcam_imu_sample))
  {
    depthcam_imu_sample sample{};
    std::memcpy(&sample, f.data, sizeof(sample));

    std::lock_guard lock{m_imu_mutex};
    if(m_imu_cb)
      m_imu_cb(sample);
  }

  if(f.release)
    f.release(f.owner);
}

void InputStream::handleImage(StreamOutput& out, const depthcam_frame& f)
{
  // Every path below must either take ownership of the buffer or release it,
  // exactly once.

  // Nothing is drawing it: give the buffer straight back. Queuing it would
  // only pin a backend buffer until the queue overflowed.
  if(out.consumers.load(std::memory_order_acquire) <= 0)
  {
    stamp(out, f, nullptr);
    if(f.release)
      f.release(f.owner);
    return;
  }

  if(out.queue.size() >= max_queued_frames)
  {
    out.stats.dropped++;
    stamp(out, f, nullptr);
    if(f.release)
      f.release(f.owner);
    return;
  }
  out.source_format.store(f.format, std::memory_order_relaxed);

  if(const auto codec = to_codec_id(f.format); codec != AV_CODEC_ID_NONE)
  {
    ::Video::AVFramePointer decoded = decodeCompressed(out, f);
    if(f.release)
      f.release(f.owner); // the decoder copied what it needed
    if(decoded)
    {
      out.width.store(decoded->width, std::memory_order_relaxed);
      out.height.store(decoded->height, std::memory_order_relaxed);
      out.format.store(decoded->format, std::memory_order_relaxed);
      stamp(out, f, decoded.get());
      out.queue.enqueue(decoded.release());
    }
    return;
  }

  const auto pixfmt = to_av_format(f.format);
  if(pixfmt == AV_PIX_FMT_NONE)
  {
    if(f.release)
      f.release(f.owner);
    return;
  }

  ::Video::AVFramePointer frame = out.queue.newFrame();
  frame->format = pixfmt;
  frame->width = f.width;
  frame->height = f.height;

  if(!wrap_borrowed(*frame, f))
  {
    if(f.release)
      f.release(f.owner);
    return;
  }

  // The frame already owns its reference, so a failure here still releases
  // correctly when the AVFramePointer goes out of scope.
  if(!layout_planes(*frame, f))
    return;

  out.width.store(f.width, std::memory_order_relaxed);
  out.height.store(f.height, std::memory_order_relaxed);
  out.format.store(int(pixfmt), std::memory_order_relaxed);

  stamp(out, f, frame.get());
  out.queue.enqueue(frame.release());
}

void InputStream::handlePointCloud(const depthcam_frame& f)
{
  if(m_pcl.consumers.load(std::memory_order_acquire) <= 0)
  {
    stamp(m_pcl, f, nullptr);
    if(f.release)
      f.release(f.owner);
    return;
  }
  if(m_pcl.queue.size() >= max_queued_pointclouds)
  {
    m_pcl.stats.dropped++;
    stamp(m_pcl, f, nullptr);
    if(f.release)
      f.release(f.owner);
    return;
  }

  const int floats_per_point = (f.format == DEPTHCAM_FMT_XYZRGB) ? 6 : 3;
  int points = f.point_count;
  if(points <= 0)
    points = int(f.bytes / (floats_per_point * sizeof(float)));
  if(points <= 0)
  {
    if(f.release)
      f.release(f.owner);
    return;
  }

  ::Video::AVFramePointer frame = m_pcl.queue.newFrame();

  // A point cloud is not an image, but it rides the same queue as the textures.
  // width carries the point count and height the floats per point, so the
  // consumer never re-derives them from a byte size.
  frame->format = AV_PIX_FMT_NONE;
  frame->width = points;
  frame->height = floats_per_point;
  frame->linesize[0] = int(f.bytes);

  if(!wrap_borrowed(*frame, f))
  {
    if(f.release)
      f.release(f.owner);
    return;
  }

  stamp(m_pcl, f, frame.get());
  m_pcl.queue.enqueue(frame.release());
}

AVCodecContext* InputStream::codecContext(AVCodecID id)
{
  AVCodecContext** slot = nullptr;
  switch(id)
  {
    case AV_CODEC_ID_MJPEG:
      slot = &m_codecMJPEG;
      break;
    case AV_CODEC_ID_H264:
      slot = &m_codec264;
      break;
    case AV_CODEC_ID_HEVC:
      slot = &m_codec265;
      break;
    default:
      return nullptr;
  }

  if(*slot)
    return *slot;

  const AVCodec* codec = avcodec_find_decoder(id);
  if(!codec)
    return nullptr;

  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  if(!ctx)
    return nullptr;
  if(avcodec_open2(ctx, codec, nullptr) < 0)
  {
    avcodec_free_context(&ctx);
    return nullptr;
  }

  *slot = ctx;
  return ctx;
}

void InputStream::releaseCodecs()
{
  for(auto* slot : {&m_codecMJPEG, &m_codec264, &m_codec265})
    if(*slot)
      avcodec_free_context(slot);
  if(m_packet)
    av_packet_free(&m_packet);
}

::Video::AVFramePointer
InputStream::decodeCompressed(StreamOutput& out, const depthcam_frame& f)
{
  AVCodecContext* ctx = codecContext(to_codec_id(f.format));
  if(!ctx)
    return nullptr;

  // av_init_packet was deprecated in FFmpeg 5 and removed in 7.
  if(!m_packet)
  {
    m_packet = av_packet_alloc();
    if(!m_packet)
      return nullptr;
  }

  m_packet->data
      = const_cast<uint8_t*>(static_cast<const uint8_t*>(f.data));
  m_packet->size = int(f.bytes);

  if(avcodec_send_packet(ctx, m_packet) < 0)
    return nullptr;

  ::Video::AVFramePointer frame = out.queue.newFrame();
  if(!frame)
    return nullptr;
  if(avcodec_receive_frame(ctx, frame.get()) < 0)
    return nullptr;
  return frame;
}

InputStreamExtractor::InputStreamExtractor(
    std::shared_ptr<InputStream> s, StreamOutput& out, QString f) noexcept
    : filter{std::move(f)}
    , m_stream{std::move(s)}
    , m_out{out}
{
  m_stream->registerExtractor();
  this->realTime = true;
  this->dts_per_flicks = 0;
  this->flicks_per_dts = 0;
  refreshMetadata();
}

InputStreamExtractor::~InputStreamExtractor() = default;

void InputStreamExtractor::refreshMetadata() noexcept
{
  this->width = m_out.width.load(std::memory_order_relaxed);
  this->height = m_out.height.load(std::memory_order_relaxed);
  this->fps = m_out.fps.load(std::memory_order_relaxed);
  this->pixel_format
      = static_cast<AVPixelFormat>(m_out.format.load(std::memory_order_relaxed));
}

bool InputStreamExtractor::start() noexcept
{
  const bool ok = m_stream->start();
  refreshMetadata();
  return ok;
}

void InputStreamExtractor::stop() noexcept
{
  // Not m_stream->stop(): the other nodes may still be rendering from the same
  // camera.
  m_stream->requestStop();
}

AVFrame* InputStreamExtractor::dequeue_frame() noexcept
{
  return m_out.queue.dequeue();
}

void InputStreamExtractor::release_frame(AVFrame* frame) noexcept
{
  m_out.queue.release(frame);
}

}
