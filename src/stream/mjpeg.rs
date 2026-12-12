use arc_swap::ArcSwap;
use parking_lot::Mutex as ParkingMutex;
use parking_lot::RwLock as ParkingRwLock;
use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::broadcast;
use tracing::debug;
use tracing::{info, warn};

/// Generation token paired with `client_id` so [`unregister_client`] ignores stale drops.
pub type ClientGeneration = u64;
use crate::config::EncoderType;
use crate::video::codec::traits::{EncodedFrame, EncoderConfig};
use crate::video::codec::JpegEncoder;
use crate::video::format::PixelFormat;
use crate::video::VideoFrame;

pub type ClientId = String;
#[derive(Clone, Copy, PartialEq, Eq)]
struct RawFrameFingerprint {
    resolution: crate::video::format::Resolution,
    format: PixelFormat,
    stride: u32,
    online: bool,
    len: usize,
    hash: u64,
    quality: u32,
}
struct JpegEncoderState {
    encoder: JpegBackend,
    resolution: crate::video::format::Resolution,
    format: PixelFormat,
    stride: u32,
    quality: u32,
    quality_retry: Option<(u32, Instant)>,
    last_input: Option<RawFrameFingerprint>,
    last_frame: Option<VideoFrame>,
}

enum JpegBackend {
    Software(JpegEncoder),
    #[cfg(target_os = "linux")]
    V4l2(crate::video::codec::v4l2_jpeg::V4l2JpegEncoder),
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum JpegBackendKind {
    Auto,
    Software,
    V4l2,
    Passthrough,
    Inactive,
}

impl JpegBackendKind {
    fn load(value: &AtomicU8) -> Self {
        match value.load(Ordering::SeqCst) {
            x if x == Self::Auto as u8 => Self::Auto,
            x if x == Self::Software as u8 => Self::Software,
            x if x == Self::V4l2 as u8 => Self::V4l2,
            x if x == Self::Passthrough as u8 => Self::Passthrough,
            _ => Self::Inactive,
        }
    }

    fn store(self, value: &AtomicU8) {
        value.store(self as u8, Ordering::SeqCst);
    }
}

impl JpegEncoderState {
    fn new(frame: &VideoFrame, quality: u32, preference: JpegBackendKind) -> Result<Self, String> {
        #[cfg(target_os = "linux")]
        let encoder = if preference != JpegBackendKind::Software {
            match crate::video::codec::v4l2_jpeg::V4l2JpegEncoder::new(frame, quality) {
                Ok(encoder) => JpegBackend::V4l2(encoder),
                Err(error) if preference == JpegBackendKind::Auto => {
                    info!("MJPEG: V4L2 JPEG unavailable ({error}); using software JPEG");
                    JpegBackend::Software(
                        JpegEncoder::new(EncoderConfig::jpeg(frame.resolution, quality))
                            .map_err(|e| e.to_string())?,
                    )
                }
                Err(error) => return Err(error),
            }
        } else {
            JpegBackend::Software(
                JpegEncoder::new(EncoderConfig::jpeg(frame.resolution, quality))
                    .map_err(|e| e.to_string())?,
            )
        };
        #[cfg(not(target_os = "linux"))]
        let encoder = if preference == JpegBackendKind::V4l2 {
            return Err("V4L2 JPEG is only available on Linux".into());
        } else {
            JpegBackend::Software(
                JpegEncoder::new(EncoderConfig::jpeg(frame.resolution, quality))
                    .map_err(|e| e.to_string())?,
            )
        };
        Ok(Self {
            encoder,
            resolution: frame.resolution,
            format: frame.format,
            stride: frame.stride,
            quality,
            quality_retry: None,
            last_input: None,
            last_frame: None,
        })
    }

    fn set_quality(&mut self, quality: u32) -> Result<(), String> {
        match &mut self.encoder {
            JpegBackend::Software(encoder) => {
                encoder.set_quality(quality).map_err(|e| e.to_string())?
            }
            #[cfg(target_os = "linux")]
            JpegBackend::V4l2(encoder) => encoder.set_quality(quality)?,
        }
        self.quality = quality;
        Ok(())
    }

    fn recreate_for_quality(
        &mut self,
        frame: &VideoFrame,
        quality: u32,
        preference: JpegBackendKind,
    ) -> Result<(), String> {
        // Do not discard a working encoder until its replacement is ready.
        let replacement = Self::new(frame, quality, preference)?;
        *self = replacement;
        Ok(())
    }

    fn encode(&mut self, frame: &VideoFrame, sequence: u64) -> Result<EncodedFrame, String> {
        match &mut self.encoder {
            JpegBackend::Software(encoder) => match frame.format {
                PixelFormat::Yuyv => encoder.encode_yuyv(frame.data(), sequence),
                PixelFormat::Yvyu => encoder.encode_yvyu(frame.data(), sequence),
                PixelFormat::Nv12 => encoder.encode_nv12(frame.data(), sequence),
                PixelFormat::Nv16 => encoder.encode_nv16(frame.data(), sequence),
                PixelFormat::Nv24 => encoder.encode_nv24(frame.data(), sequence),
                PixelFormat::Rgb24 => encoder.encode_rgb(frame.data(), sequence),
                PixelFormat::Bgr24 => encoder.encode_bgr(frame.data(), sequence),
                _ => {
                    return Err(format!(
                        "Unsupported format for JPEG encoding: {}",
                        frame.format
                    ))
                }
            }
            .map_err(|e| e.to_string()),
            #[cfg(target_os = "linux")]
            JpegBackend::V4l2(encoder) => encoder
                .encode(frame)
                .map(|bytes| EncodedFrame::jpeg(bytes.into(), frame.resolution, sequence)),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ClientSession {
    pub id: ClientId,
    pub generation: ClientGeneration,
    keep_on_reconfigure: bool,
    pub connected_at: Instant,
    pub last_activity: Instant,
    pub frames_sent: u64,
    pub fps_calculator: FpsCalculator,
}

impl ClientSession {
    pub fn new(id: ClientId, generation: ClientGeneration) -> Self {
        let now = Instant::now();
        Self {
            id,
            generation,
            keep_on_reconfigure: false,
            connected_at: now,
            last_activity: now,
            frames_sent: 0,
            fps_calculator: FpsCalculator::new(),
        }
    }

    pub fn connected_elapsed(&self) -> Duration {
        self.connected_at.elapsed()
    }
}

#[derive(Debug, Clone)]
pub struct FpsCalculator {
    frame_times: VecDeque<Instant>,
    window: Duration,
}

impl FpsCalculator {
    pub fn new() -> Self {
        Self {
            frame_times: VecDeque::with_capacity(120),
            window: Duration::from_secs(1),
        }
    }

    pub fn record_frame(&mut self) {
        let now = Instant::now();
        self.frame_times.push_back(now);
        self.prune(now);
    }

    /// Rolling-window FPS sample count (~1s).
    pub fn current_fps(&mut self) -> u32 {
        self.prune(Instant::now());
        self.frame_times.len() as u32
    }

    fn prune(&mut self, now: Instant) {
        let cutoff = now - self.window;
        while matches!(self.frame_times.front(), Some(&t) if t < cutoff) {
            self.frame_times.pop_front();
        }
    }
}

#[derive(Debug, Clone)]
pub struct AutoPauseConfig {
    pub enabled: bool,
    pub shutdown_delay_secs: u64,
    pub client_timeout_secs: u64,
}

impl Default for AutoPauseConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            shutdown_delay_secs: 10,
            client_timeout_secs: 30,
        }
    }
}

pub struct MjpegStreamHandler {
    current_frame: ArcSwap<Option<VideoFrame>>,
    frame_notify: broadcast::Sender<()>,
    online: AtomicBool,
    sequence: AtomicU64,
    clients: ParkingRwLock<HashMap<ClientId, ClientSession>>,
    next_generation: AtomicU64,
    auto_pause_config: ParkingRwLock<AutoPauseConfig>,
    last_frame_ts: ParkingRwLock<Option<Instant>>,
    dropped_same_frames: AtomicU64,
    max_drop_same_frames: AtomicU64,
    jpeg_encoder: ParkingMutex<Option<JpegEncoderState>>,
    jpeg_backend: AtomicU8,
    active_jpeg_backend: AtomicU8,
    last_jpeg_error: ParkingMutex<Option<String>>,
    jpeg_quality: AtomicU64,
}

impl MjpegStreamHandler {
    pub fn new() -> Self {
        Self::with_drop_limit(100)
    }

    pub fn with_drop_limit(max_drop: u64) -> Self {
        let (frame_notify, _) = broadcast::channel(16);
        Self {
            current_frame: ArcSwap::from_pointee(None),
            frame_notify,
            online: AtomicBool::new(false),
            sequence: AtomicU64::new(0),
            clients: ParkingRwLock::new(HashMap::new()),
            next_generation: AtomicU64::new(1),
            jpeg_encoder: ParkingMutex::new(None),
            jpeg_backend: AtomicU8::new(JpegBackendKind::Auto as u8),
            active_jpeg_backend: AtomicU8::new(JpegBackendKind::Inactive as u8),
            last_jpeg_error: ParkingMutex::new(None),
            auto_pause_config: ParkingRwLock::new(AutoPauseConfig::default()),
            last_frame_ts: ParkingRwLock::new(None),
            dropped_same_frames: AtomicU64::new(0),
            max_drop_same_frames: AtomicU64::new(max_drop),
            jpeg_quality: AtomicU64::new(80),
        }
    }

    pub fn set_jpeg_quality(&self, quality: u8) {
        let clamped = quality.clamp(1, 100) as u64;
        self.jpeg_quality.store(clamped, Ordering::Relaxed);
    }

    /// Use the existing stream encoder preference for raw-to-JPEG encoding.
    pub fn set_encoder_backend(&self, encoder: &EncoderType) {
        let backend = match encoder {
            EncoderType::Auto => JpegBackendKind::Auto,
            EncoderType::V4l2m2m => JpegBackendKind::V4l2,
            EncoderType::Software => JpegBackendKind::Software,
            _ => {
                info!(
                    "MJPEG uses software JPEG with the {} encoder preference",
                    encoder.display_name()
                );
                JpegBackendKind::Software
            }
        };
        if self.jpeg_backend.swap(backend as u8, Ordering::SeqCst) != backend as u8 {
            let mut encoder = self.jpeg_encoder.lock();
            encoder.take();
            self.last_jpeg_error.lock().take();
            JpegBackendKind::Inactive.store(&self.active_jpeg_backend);
        }
    }

    pub(crate) fn active_encoder(&self) -> Option<&'static str> {
        match JpegBackendKind::load(&self.active_jpeg_backend) {
            JpegBackendKind::Software => Some("software"),
            JpegBackendKind::V4l2 => Some("v4l2m2m"),
            JpegBackendKind::Passthrough => Some("passthrough"),
            _ => None,
        }
    }

    #[cfg(target_os = "linux")]
    pub(crate) fn dma_preference(&self) -> JpegBackendKind {
        JpegBackendKind::load(&self.jpeg_backend)
    }

    #[cfg(target_os = "linux")]
    pub(crate) fn wants_dma_encoder(&self) -> bool {
        self.dma_preference() != JpegBackendKind::Software
            && crate::video::codec::v4l2_common::dmabuf_enabled()
    }

    #[cfg(target_os = "linux")]
    pub(crate) fn dma_quality(&self) -> u32 {
        self.jpeg_quality.load(Ordering::Relaxed) as u32
    }

    pub fn update_frame(&self, frame: VideoFrame) {
        let _ = self.try_update_frame(frame);
    }

    pub(crate) fn try_update_frame(&self, frame: VideoFrame) -> Result<bool, String> {
        self.update_frame_with_backend(frame, JpegBackendKind::Passthrough)
    }

    #[cfg(target_os = "linux")]
    pub(crate) fn update_dma_frame(&self, frame: VideoFrame) -> Result<bool, String> {
        self.update_frame_with_backend(frame, JpegBackendKind::V4l2)
    }

    fn update_frame_with_backend(
        &self,
        frame: VideoFrame,
        compressed_backend: JpegBackendKind,
    ) -> Result<bool, String> {
        let has_clients = !self.clients.read().is_empty();
        if !has_clients {
            self.dropped_same_frames.store(0, Ordering::Relaxed);
            self.sequence.fetch_add(1, Ordering::Relaxed);
            self.online.store(frame.online, Ordering::SeqCst);
            *self.last_frame_ts.write() = Some(Instant::now());

            if frame.format.is_compressed() {
                compressed_backend.store(&self.active_jpeg_backend);
                self.current_frame.store(Arc::new(Some(frame)));
            } else {
                self.current_frame.store(Arc::new(None));
            }
            return Ok(false);
        }

        let frame = if !frame.format.is_compressed() {
            match self.encode_to_jpeg(&frame) {
                Ok(jpeg_frame) => {
                    self.last_jpeg_error.lock().take();
                    jpeg_frame
                }
                Err(e) => {
                    let mut last_error = self.last_jpeg_error.lock();
                    if last_error.as_deref() != Some(e.as_str()) {
                        warn!("Failed to encode frame to JPEG: {}", e);
                        *last_error = Some(e.clone());
                    }
                    return Err(e);
                }
            }
        } else {
            self.last_jpeg_error.lock().take();
            compressed_backend.store(&self.active_jpeg_backend);
            frame
        };

        let max_drop = self.max_drop_same_frames.load(Ordering::Relaxed);
        if max_drop > 0 && frame.online {
            let current = self.current_frame.load();
            if let Some(ref prev_frame) = **current {
                let dropped_count = self.dropped_same_frames.load(Ordering::Relaxed);

                if dropped_count < max_drop && frames_are_identical(prev_frame, &frame) {
                    let last_ts = *self.last_frame_ts.read();
                    let should_force_send = if let Some(ts) = last_ts {
                        ts.elapsed() >= Duration::from_secs(1)
                    } else {
                        false
                    };

                    if !should_force_send {
                        self.dropped_same_frames.fetch_add(1, Ordering::Relaxed);
                        return Ok(true);
                    }
                }
            }
        }

        self.dropped_same_frames.store(0, Ordering::Relaxed);

        self.sequence.fetch_add(1, Ordering::Relaxed);
        self.online.store(frame.online, Ordering::SeqCst);
        *self.last_frame_ts.write() = Some(Instant::now());
        self.current_frame.store(Arc::new(Some(frame)));

        let _ = self.frame_notify.send(());
        Ok(true)
    }
    fn encode_to_jpeg(&self, frame: &VideoFrame) -> Result<VideoFrame, String> {
        let resolution = frame.resolution;
        let sequence = self.sequence.load(Ordering::Relaxed);
        let desired_quality = self.jpeg_quality.load(Ordering::Relaxed) as u32;
        let mut encoder_guard = self.jpeg_encoder.lock();
        let preference = JpegBackendKind::load(&self.jpeg_backend);
        let needs_encoder = encoder_guard.as_ref().is_none_or(|state| {
            state.resolution != resolution
                || state.format != frame.format
                || state.stride != frame.stride
        });
        if needs_encoder {
            // Some devices allow only one encoder context at a time.
            encoder_guard.take();
            JpegBackendKind::Inactive.store(&self.active_jpeg_backend);
            *encoder_guard = Some(JpegEncoderState::new(frame, desired_quality, preference)?);
        }
        let state = encoder_guard.as_mut().expect("JPEG encoder initialized");
        const QUALITY_RETRY_DELAY: Duration = Duration::from_secs(1);
        let retry_quality = state
            .quality_retry
            .is_none_or(|(quality, after)| quality != desired_quality || Instant::now() >= after);
        if state.quality != desired_quality && retry_quality {
            if let Err(error) = state.set_quality(desired_quality) {
                debug!("Recreating JPEG encoder after quality change: {error}");
                match state.recreate_for_quality(frame, desired_quality, preference) {
                    Ok(()) => {}
                    Err(rebuild_error) => {
                        let previous_quality = state.quality;
                        if let Err(restore_error) = state.set_quality(previous_quality) {
                            warn!("Could not restore JPEG quality: {restore_error}");
                        }
                        warn!(
                            "Keeping JPEG encoder at quality {previous_quality}: {rebuild_error}"
                        );
                        state.quality_retry =
                            Some((desired_quality, Instant::now() + QUALITY_RETRY_DELAY));
                    }
                }
            } else {
                state.quality_retry = None;
            }
        }
        // Cache the quality actually in use if a requested change failed.
        let fingerprint = RawFrameFingerprint {
            resolution,
            format: frame.format,
            stride: frame.stride,
            online: frame.online,
            len: frame.len(),
            hash: frame.get_hash(),
            quality: state.quality,
        };
        if state.last_input == Some(fingerprint) {
            if let Some(mut cached) = state.last_frame.clone() {
                cached.sequence = sequence;
                cached.capture_ts = frame.capture_ts;
                cached.online = frame.online;
                return Ok(cached);
            }
        }
        let encoded = match state.encode(frame, sequence) {
            Ok(encoded) => encoded,
            #[cfg(target_os = "linux")]
            Err(error)
                if preference == JpegBackendKind::Auto
                    && matches!(state.encoder, JpegBackend::V4l2(_)) =>
            {
                warn!("MJPEG: V4L2 JPEG encoding failed ({error}); using software JPEG");
                *state = JpegEncoderState::new(frame, desired_quality, JpegBackendKind::Software)?;
                state.encode(frame, sequence)?
            }
            Err(error) => {
                // A failed V4L2 encode stops its queues; reopen on the next frame.
                encoder_guard.take();
                JpegBackendKind::Inactive.store(&self.active_jpeg_backend);
                return Err(error);
            }
        };
        let backend = match &state.encoder {
            JpegBackend::Software(_) => JpegBackendKind::Software,
            #[cfg(target_os = "linux")]
            JpegBackend::V4l2(_) => JpegBackendKind::V4l2,
        };
        backend.store(&self.active_jpeg_backend);

        let mut jpeg = VideoFrame::new(encoded.data, resolution, PixelFormat::Mjpeg, 0, sequence);
        jpeg.capture_ts = frame.capture_ts;
        jpeg.online = frame.online;
        state.last_input = Some(fingerprint);
        state.last_frame = Some(jpeg.clone());
        Ok(jpeg)
    }

    pub fn set_offline(&self) {
        let mut encoder = self.jpeg_encoder.lock();
        encoder.take();
        JpegBackendKind::Inactive.store(&self.active_jpeg_backend);
        self.online.store(false, Ordering::SeqCst);
        drop(encoder);
        let _ = self.frame_notify.send(());
    }

    pub fn set_online(&self) {
        self.online.store(true, Ordering::SeqCst);
    }

    pub fn is_online(&self) -> bool {
        self.online.load(Ordering::SeqCst)
    }

    pub fn client_count(&self) -> u64 {
        self.clients.read().len() as u64
    }

    /// Connects `client_id`; return value must be passed to [`unregister_client`].
    pub fn register_client(&self, client_id: ClientId) -> ClientGeneration {
        self.register(client_id, false)
    }

    fn register(&self, client_id: ClientId, keep_on_reconfigure: bool) -> ClientGeneration {
        let generation = self.next_generation.fetch_add(1, Ordering::Relaxed);
        let mut session = ClientSession::new(client_id.clone(), generation);
        session.keep_on_reconfigure = keep_on_reconfigure;
        self.clients.write().insert(client_id.clone(), session);
        info!(
            "Client {} connected (total: {})",
            client_id,
            self.client_count()
        );
        generation
    }

    pub fn unregister_client(&self, client_id: &str, expected_generation: ClientGeneration) {
        let mut clients = self.clients.write();
        match clients.get(client_id) {
            Some(session) if session.generation == expected_generation => {}
            _ => return,
        }
        if let Some(session) = clients.remove(client_id) {
            let duration = session.connected_elapsed();
            let duration_secs = duration.as_secs_f32();
            let avg_fps = if duration_secs > 0.1 {
                session.frames_sent as f32 / duration_secs
            } else {
                0.0
            };
            info!(
                "Client {} disconnected after {:.1}s ({} frames, {:.1} avg FPS)",
                client_id, duration_secs, session.frames_sent, avg_fps
            );
        }
    }

    pub fn record_frame_sent(&self, client_id: &str) {
        if let Some(session) = self.clients.write().get_mut(client_id) {
            session.last_activity = Instant::now();
            session.frames_sent += 1;
            session.fps_calculator.record_frame();
        }
    }

    pub fn get_clients_stat(&self) -> HashMap<String, crate::events::types::ClientStats> {
        // write() because `current_fps()` mutates the underlying VecDeque
        // to prune stale samples. Held for ~microseconds, called once per
        // second by the stats broadcaster.
        self.clients
            .write()
            .iter_mut()
            .map(|(id, session)| {
                (
                    id.clone(),
                    crate::events::types::ClientStats {
                        id: id.clone(),
                        fps: session.fps_calculator.current_fps(),
                        connected_secs: session.connected_elapsed().as_secs(),
                    },
                )
            })
            .collect()
    }

    pub fn auto_pause_config(&self) -> AutoPauseConfig {
        self.auto_pause_config.read().clone()
    }

    pub fn current_frame(&self) -> Option<VideoFrame> {
        (**self.current_frame.load()).clone()
    }

    pub fn subscribe(&self) -> broadcast::Receiver<()> {
        self.frame_notify.subscribe()
    }

    pub fn disconnect_http_clients(&self) {
        let count = {
            let mut clients = self.clients.write();
            let before = clients.len();
            clients.retain(|_, session| session.keep_on_reconfigure);
            before - clients.len()
        };
        let remaining = self.client_count();
        if count > 0 {
            info!(
                "Disconnected {} MJPEG clients for config change (remaining: {})",
                count, remaining
            );
        }
        // Wake all subscribers. HTTP MJPEG clients will close, while persistent
        // plugin subscribers wait for the next frame after capture restarts.
        self.set_offline();
    }
}

pub struct ClientGuard {
    client_id: ClientId,
    generation: ClientGeneration,
    handler: Arc<MjpegStreamHandler>,
}

impl ClientGuard {
    pub fn new(client_id: ClientId, handler: Arc<MjpegStreamHandler>) -> Self {
        let generation = handler.register_client(client_id.clone());
        Self {
            client_id,
            generation,
            handler,
        }
    }

    pub(crate) fn persistent(client_id: ClientId, handler: Arc<MjpegStreamHandler>) -> Self {
        let generation = handler.register(client_id.clone(), true);
        Self { client_id, generation, handler }
    }

    pub fn id(&self) -> &ClientId {
        &self.client_id
    }
}

impl Drop for ClientGuard {
    fn drop(&mut self) {
        self.handler
            .unregister_client(&self.client_id, self.generation);
    }
}

impl MjpegStreamHandler {
    pub fn start_cleanup_task(self: Arc<Self>) {
        let handler = self.clone();
        tokio::spawn(async move {
            let mut interval = tokio::time::interval(Duration::from_secs(5));

            loop {
                interval.tick().await;

                let timeout_secs = handler.auto_pause_config().client_timeout_secs;
                let timeout = Duration::from_secs(timeout_secs);
                let now = Instant::now();
                let mut stale = Vec::new();

                {
                    let clients = handler.clients.read();
                    for (id, session) in clients.iter() {
                        if now.duration_since(session.last_activity) > timeout {
                            stale.push(id.clone());
                        }
                    }
                }

                if !stale.is_empty() {
                    let mut clients = handler.clients.write();
                    for id in stale {
                        if let Some(session) = clients.remove(&id) {
                            warn!(
                                "Removed stale client {} (inactive for {:.1}s)",
                                id,
                                now.duration_since(session.last_activity).as_secs_f32()
                            );
                        }
                    }
                }
            }
        });
    }
}

fn frames_are_identical(a: &VideoFrame, b: &VideoFrame) -> bool {
    if a.len() != b.len() {
        return false;
    }

    if a.resolution.width != b.resolution.width || a.resolution.height != b.resolution.height {
        return false;
    }

    if a.format != b.format {
        return false;
    }

    if a.stride != b.stride {
        return false;
    }

    if a.online != b.online {
        return false;
    }

    let a_data = a.data();
    let b_data = b.data();
    let len = a_data.len();

    if len <= 256 {
        return a_data == b_data;
    }

    const SAMPLE: usize = 16;
    debug_assert!(len == b_data.len());

    if a_data[..SAMPLE] != b_data[..SAMPLE] {
        return false;
    }
    if a_data[len - SAMPLE..] != b_data[len - SAMPLE..] {
        return false;
    }

    let quarter = len / 4;
    let quarter_start = quarter.saturating_sub(SAMPLE / 2);
    if a_data[quarter_start..quarter_start + SAMPLE]
        != b_data[quarter_start..quarter_start + SAMPLE]
    {
        return false;
    }
    let mid = len / 2;
    let mid_start = mid.saturating_sub(SAMPLE / 2);
    if a_data[mid_start..mid_start + SAMPLE] != b_data[mid_start..mid_start + SAMPLE] {
        return false;
    }

    a.get_hash() == b.get_hash()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::video::{format::Resolution, PixelFormat};
    use bytes::Bytes;

    fn rgb_frame() -> VideoFrame {
        let resolution = Resolution::new(64, 32);
        VideoFrame::new(
            Bytes::from(vec![128; 64 * 32 * 3]),
            resolution,
            PixelFormat::Rgb24,
            64 * 3,
            0,
        )
    }

    #[test]
    fn failed_quality_replacement_keeps_the_working_encoder() {
        let frame = rgb_frame();
        let mut state = JpegEncoderState::new(&frame, 80, JpegBackendKind::Software).unwrap();
        // RGB24 is not supported by the V4L2 JPEG path, independent of hardware.
        assert!(state
            .recreate_for_quality(&frame, 60, JpegBackendKind::V4l2)
            .is_err());
        assert_eq!(state.quality, 80);
        assert!(matches!(state.encoder, JpegBackend::Software(_)));
        let jpeg = state.encode(&frame, 1).unwrap();
        let decoded = turbojpeg::decompress(&jpeg.data, turbojpeg::PixelFormat::RGB).unwrap();
        assert_eq!((decoded.width, decoded.height), (64, 32));
        state.set_quality(40).unwrap();
        assert_eq!(state.quality, 40);
    }

    #[test]
    fn auto_falls_back_to_software_and_forced_failure_is_reported() {
        let frame = rgb_frame();
        let state = JpegEncoderState::new(&frame, 80, JpegBackendKind::Auto).unwrap();
        assert!(matches!(state.encoder, JpegBackend::Software(_)));
        let handler = Arc::new(MjpegStreamHandler::with_drop_limit(0));
        let _guard = ClientGuard::new("jpeg-failure".into(), handler.clone());
        handler.set_online();
        handler.set_encoder_backend(&EncoderType::V4l2m2m);
        assert!(handler.try_update_frame(frame.clone()).is_err());
        assert_eq!(handler.active_encoder(), None);
        handler.set_encoder_backend(&EncoderType::Software);
        assert!(handler.try_update_frame(frame).unwrap());
        assert_eq!(handler.active_encoder(), Some("software"));
    }

    #[test]
    fn reports_actual_mjpeg_backend_and_format_changes() {
        let handler = Arc::new(MjpegStreamHandler::with_drop_limit(0));
        let _guard = ClientGuard::new("jpeg-status".into(), handler.clone());
        handler.set_encoder_backend(&EncoderType::Software);
        handler.set_online();
        assert_eq!(handler.active_encoder(), None);
        assert!(handler
            .try_update_frame(raw_frame(Resolution::new(64, 32), 1))
            .unwrap());
        assert_eq!(handler.active_encoder(), Some("software"));
        let jpeg = handler.current_frame().unwrap();
        #[cfg(target_os = "linux")]
        {
            assert!(handler.update_dma_frame(jpeg.clone()).unwrap());
            assert_eq!(handler.active_encoder(), Some("v4l2m2m"));
        }
        assert!(handler.try_update_frame(jpeg).unwrap());
        assert_eq!(handler.active_encoder(), Some("passthrough"));
        let yuyv = VideoFrame::new(
            Bytes::from(vec![128; 64 * 32 * 2]),
            Resolution::new(64, 32),
            PixelFormat::Yuyv,
            64 * 2,
            2,
        );
        assert!(handler.try_update_frame(yuyv).unwrap());
        let encoded = handler.current_frame().unwrap();
        let decoded = turbojpeg::decompress(encoded.data(), turbojpeg::PixelFormat::RGB).unwrap();
        assert_eq!((decoded.width, decoded.height), (64, 32));
        assert_eq!(handler.active_encoder(), Some("software"));
        handler.set_offline();
        assert_eq!(handler.active_encoder(), None);
    }
    fn raw_frame(resolution: Resolution, sequence: u64) -> VideoFrame {
        VideoFrame::new(
            Bytes::from(vec![
                128;
                resolution.width as usize
                    * resolution.height as usize
                    * 3
                    / 2
            ]),
            resolution,
            PixelFormat::Nv12,
            resolution.width,
            sequence,
        )
    }
    #[test]
    fn raw_cache_reuses_bytes_but_invalidates_on_input_and_quality_changes() {
        let handler = Arc::new(MjpegStreamHandler::with_drop_limit(0));
        handler.set_encoder_backend(&EncoderType::Software);
        let _guard = ClientGuard::new("raw-test".into(), handler.clone());
        let resolution = Resolution::new(64, 32);
        handler.update_frame(raw_frame(resolution, 1));
        let first = handler.current_frame().unwrap();
        let next_input = raw_frame(resolution, 2);
        let capture_ts = next_input.capture_ts;
        handler.update_frame(next_input);
        let repeated = handler.current_frame().unwrap();
        assert_eq!(first.data().as_ptr(), repeated.data().as_ptr());
        assert_ne!(first.sequence, repeated.sequence);
        assert_eq!(repeated.capture_ts, capture_ts);

        handler.set_jpeg_quality(40);
        handler.update_frame(raw_frame(resolution, 3));
        let changed_quality = handler.current_frame().unwrap();
        assert_ne!(changed_quality.data().as_ptr(), repeated.data().as_ptr());
        let mut data = raw_frame(resolution, 4).data().to_vec();
        data[321] = 255; // A small change away from the fast sample positions.
        handler.update_frame(VideoFrame::new(
            Bytes::from(data),
            resolution,
            PixelFormat::Nv12,
            resolution.width,
            4,
        ));
        let changed_pixels = handler.current_frame().unwrap();
        assert_ne!(
            changed_pixels.data().as_ptr(),
            changed_quality.data().as_ptr()
        );

        let resized = Resolution::new(32, 64);
        handler.update_frame(raw_frame(resized, 5));
        let changed_resolution = handler.current_frame().unwrap();
        assert_eq!(changed_resolution.resolution, resized);
        assert_ne!(
            changed_resolution.data().as_ptr(),
            changed_pixels.data().as_ptr()
        );
    }
    #[test]
    fn raw_duplicates_skip_publication_but_forced_refresh_reuses_jpeg() {
        let handler = Arc::new(MjpegStreamHandler::new());
        handler.set_encoder_backend(&EncoderType::Software);
        let _guard = ClientGuard::new("raw-refresh-test".into(), handler.clone());
        let mut notifications = handler.subscribe();
        let resolution = Resolution::new(64, 32);
        handler.update_frame(raw_frame(resolution, 1));
        let first = handler.current_frame().unwrap();
        notifications.try_recv().unwrap();
        handler.update_frame(raw_frame(resolution, 2));
        assert!(matches!(
            notifications.try_recv(),
            Err(broadcast::error::TryRecvError::Empty)
        ));
        *handler.last_frame_ts.write() = Some(Instant::now() - Duration::from_secs(2));
        handler.update_frame(raw_frame(resolution, 3));
        notifications.try_recv().unwrap();
        let refresh = handler.current_frame().unwrap();
        assert_ne!(refresh.sequence, first.sequence);
        assert_eq!(refresh.data().as_ptr(), first.data().as_ptr());
    }

    #[tokio::test]
    async fn test_stream_handler() {
        let handler = MjpegStreamHandler::new();
        assert!(!handler.is_online());
        assert_eq!(handler.client_count(), 0);

        let _frame = VideoFrame::new(
            Bytes::from(vec![0xFF, 0xD8, 0x00, 0x00, 0xFF, 0xD9]),
            Resolution::VGA,
            PixelFormat::Mjpeg,
            0,
            1,
        );
    }

    #[test]
    fn test_fps_calculator() {
        let mut calc = FpsCalculator::new();

        assert_eq!(calc.current_fps(), 0);

        calc.record_frame();
        calc.record_frame();
        calc.record_frame();

        assert_eq!(calc.current_fps(), 3);
        assert_eq!(calc.frame_times.len(), 3);
    }

    #[test]
    fn test_fps_calculator_decays_without_new_frames() {
        let mut calc = FpsCalculator::new();
        calc.window = Duration::from_millis(50);

        calc.record_frame();
        calc.record_frame();
        assert_eq!(calc.current_fps(), 2);

        std::thread::sleep(Duration::from_millis(80));

        assert_eq!(calc.current_fps(), 0);
        assert!(calc.frame_times.is_empty());
    }

    #[test]
    fn test_client_guard_generation_isolation() {
        let handler = Arc::new(MjpegStreamHandler::new());
        let id = "shared-id".to_string();

        let stale = ClientGuard::new(id.clone(), handler.clone());
        let stale_gen = stale.generation;

        let fresh = ClientGuard::new(id.clone(), handler.clone());
        assert_ne!(stale_gen, fresh.generation);
        assert_eq!(handler.client_count(), 1);

        drop(stale);
        assert_eq!(handler.client_count(), 1);

        drop(fresh);
        assert_eq!(handler.client_count(), 0);
    }
}
