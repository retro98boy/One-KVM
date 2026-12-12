//! Synchronous DMA capture/encode worker. The capture buffer is returned only
//! after the encoder finishes reading it; other encoders use shared.rs.
use super::*;
use crate::video::capture::status::capture_recovery_status;
use crate::video::codec::registry::EncoderRegistry;
use crate::video::codec::v4l2_dmabuf::V4l2DmaEncoder;
#[cfg(feature = "rkmpp")]
use hwcodec::rkmpp_dmabuf::{DmaEncoder as RkmppEncoder, DmaEncoderConfig, DmaFormat};

#[derive(Clone, Copy)]
pub(super) enum DmaKind {
    V4l2,
    #[cfg(feature = "rkmpp")]
    Rkmpp,
}

impl DmaKind {
    fn name(self) -> &'static str {
        match self {
            Self::V4l2 => "V4L2",
            #[cfg(feature = "rkmpp")]
            Self::Rkmpp => "RKMPP",
        }
    }

    fn limit_h264_frames(self, codec: VideoEncoderType, explicit_limit: Option<u32>) -> bool {
        codec == VideoEncoderType::H264 && (matches!(self, Self::V4l2) || explicit_limit.is_some())
    }
}

pub(super) enum DmaEncoder {
    V4l2(V4l2DmaEncoder),
    #[cfg(feature = "rkmpp")]
    Rkmpp(RkmppEncoder),
}

impl DmaEncoder {
    fn frame_interval(&self) -> Option<Duration> {
        match self {
            Self::V4l2(encoder) => Some(encoder.frame_interval()),
            #[cfg(feature = "rkmpp")]
            Self::Rkmpp(_) => None,
        }
    }

    fn reconfigure(&mut self, bitrate: u32, gop: u32) -> std::result::Result<(), String> {
        match self {
            Self::V4l2(encoder) => encoder.reconfigure(bitrate, gop),
            #[cfg(feature = "rkmpp")]
            Self::Rkmpp(encoder) => encoder.reconfigure(bitrate, gop),
        }
    }
}

pub(super) fn eligible_v4l2(config: &SharedVideoPipelineConfig) -> bool {
    if !crate::video::codec::v4l2_common::dmabuf_enabled()
        || config.output_codec != VideoEncoderType::H264
        || config.input_format.is_compressed()
    {
        return false;
    }
    // An explicitly selected V4L2 backend does not require FFmpeg's V4L2
    // probe: the DMA path discovers and configures the encoder itself.
    let selected = config.encoder_backend.or_else(|| {
        EncoderRegistry::global()
            .best_available_encoder(config.output_codec)
            .map(|encoder| encoder.backend)
    });
    selected == Some(EncoderBackend::V4l2m2m)
}

pub(super) fn prepare_v4l2(
    stream: &mut CaptureStream,
    config: &mut SharedVideoPipelineConfig,
) -> Result<DmaEncoder> {
    let encoder = V4l2DmaEncoder::new(stream, config.fps, config.bitrate_preset)?;
    config.fps = encoder.fps();
    Ok(DmaEncoder::V4l2(encoder))
}

#[cfg(feature = "rkmpp")]
pub(super) fn eligible(config: &SharedVideoPipelineConfig) -> bool {
    if std::env::var("ONE_KVM_RKMPP_DMABUF").as_deref() == Ok("0") {
        return false;
    }
    // The UVC per-frame mapping needed by older BSPs costs more than copying
    // compressed packets in our current tests. Keep JPEG DMA opt-in; raw DMA
    // remains automatic. The existing JPEG hardware transcode is the default.
    if config.input_format == PixelFormat::Mjpeg
        && std::env::var("ONE_KVM_RKMPP_MJPEG_DMABUF").as_deref() != Ok("1")
    {
        return false;
    }
    let registry = EncoderRegistry::global();
    let selected = match config.encoder_backend {
        Some(backend) => registry.encoder_with_backend(config.output_codec, backend),
        None => registry.best_available_encoder(config.output_codec),
    };
    rkmpp_dma_eligible(
        selected.map(|e| e.backend),
        config.output_codec,
        config.input_format,
    )
}

#[cfg(feature = "rkmpp")]
pub(super) fn prepare(
    stream: &CaptureStream,
    config: &SharedVideoPipelineConfig,
) -> Result<DmaEncoder> {
    let buffers = stream
        .export_dmabufs()
        .map_err(|e| AppError::VideoError(e.to_string()))?;
    RkmppEncoder::new(
        DmaEncoderConfig {
            width: config.resolution.width,
            height: config.resolution.height,
            stride: stream.stride(),
            format: match stream.format() {
                PixelFormat::Nv12 => DmaFormat::Nv12,
                PixelFormat::Bgr24 => DmaFormat::Bgr24,
                PixelFormat::Yuyv => DmaFormat::Yuyv,
                PixelFormat::Rgb24 => DmaFormat::Rgb24,
                PixelFormat::Mjpeg => DmaFormat::Mjpeg,
                _ => return Err(AppError::VideoError("Unsupported DMA format".into())),
            },
            hevc: config.output_codec == VideoEncoderType::H265,
            fps: config.fps,
            bitrate_kbps: config.bitrate_kbps(),
            gop: config.gop_size().max(1),
            color: stream.dma_color(),
        },
        buffers,
    )
    .map(DmaEncoder::Rkmpp)
    .map_err(AppError::VideoError)
}

enum CaptureEncoder {
    Dma(DmaEncoder),
    Copy(Box<EncoderThreadState>),
}

// Field order is intentional, including during unwinding: destroy the encoder
// and its imported FDs before STREAMOFF/unmap/REQBUFS(0).
struct ActiveCapture {
    encoder: Option<CaptureEncoder>,
    stream: CaptureStream,
}

impl ActiveCapture {
    fn fallback(&mut self, config: &SharedVideoPipelineConfig) -> Result<()> {
        drop(self.encoder.take());
        self.encoder = Some(CaptureEncoder::Copy(Box::new(build_encoder_state(config)?)));
        Ok(())
    }
}

struct Completion(Arc<SharedVideoPipeline>);
impl Drop for Completion {
    fn drop(&mut self) {
        self.0.running_flag.store(false, Ordering::Release);
        self.0.clear_cmd_tx();
        let _ = self.0.encoder_done.send(true);
        let _ = self.0.running.send(false);
        info!("DMA capture/encode worker stopped and device resources released");
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn start(
    pipeline: Arc<SharedVideoPipeline>,
    initial: Option<(CaptureStream, DmaEncoder)>,
    kind: DmaKind,
    config: SharedVideoPipelineConfig,
    capture_fps: u32,
    device: std::path::PathBuf,
    buffer_count: u32,
    bridge: BridgeContext,
) -> Result<()> {
    let (tx, rx) = mpsc::unbounded_channel();
    *pipeline.cmd_tx.write() = Some(tx);
    pipeline.running_flag.store(true, Ordering::Release);
    let _ = pipeline.encoder_done.send(false);
    let _ = pipeline.running.send(true);
    let worker = pipeline.clone();
    let active = initial.map(|(stream, encoder)| ActiveCapture {
        encoder: Some(CaptureEncoder::Dma(encoder)),
        stream,
    });
    let result = std::thread::Builder::new()
        .name("video-dmabuf".into())
        .spawn(move || {
            let _completion = Completion(worker.clone());
            if let Err(error) = run(
                &worker,
                active,
                kind,
                config,
                capture_fps,
                device,
                buffer_count,
                bridge,
                rx,
            ) {
                error!("{} DMA worker failed: {}", kind.name(), error);
            }
        });
    if let Err(error) = result {
        drop(Completion(pipeline));
        return Err(AppError::VideoError(format!(
            "Failed to start DMA worker: {error}"
        )));
    }
    info!("{} DMA capture/encode worker started", kind.name());
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run(
    pipeline: &Arc<SharedVideoPipeline>,
    initial: Option<ActiveCapture>,
    kind: DmaKind,
    mut config: SharedVideoPipelineConfig,
    mut capture_fps: u32,
    device: std::path::PathBuf,
    buffer_count: u32,
    bridge: BridgeContext,
    mut commands: mpsc::UnboundedReceiver<PipelineCmd>,
) -> Result<()> {
    let policy = CaptureRecoveryPolicy::new(config.control_mode);
    let mut active = initial;
    let mut allow_dma = true;
    let mut failures = 0u32;
    let mut idle_since: Option<Instant> = None;
    let buffer_pool = Arc::new(FrameBufferPool::new(2)); // allocated only on fallback
    let mut fps_frames = 0u32;
    let mut fps_start = Instant::now();
    let initial_interval = active
        .as_ref()
        .and_then(|capture| match capture.encoder.as_ref() {
            Some(CaptureEncoder::Dma(encoder)) => encoder.frame_interval(),
            _ => None,
        });
    let mut frame_limiter = FrameRateLimiter::with_interval(
        kind.limit_h264_frames(config.output_codec, pipeline.h264_max_fps)
            .then_some(config.fps),
        initial_interval,
    );
    let errors = LogThrottler::with_secs(5);

    while pipeline.running_flag.load(Ordering::Acquire) {
        if pipeline
            .capture_keep_alive
            .is_idle(pipeline.subscriber_count())
        {
            if idle_since.get_or_insert_with(Instant::now).elapsed()
                >= Duration::from_secs(AUTO_STOP_GRACE_PERIOD_SECS)
            {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
            continue;
        }
        idle_since = None;

        while let Ok(command) = commands.try_recv() {
            let PipelineCmd::SetBitrate { preset } = command;
            // Preserve Custom values and preset-specific GOPs across fallback/reopen.
            config.bitrate_preset = preset;
            if let Some(capture) = active.as_mut() {
                match capture.encoder.as_mut().expect("active encoder") {
                    CaptureEncoder::Dma(encoder) => {
                        if let Err(error) =
                            encoder.reconfigure(config.bitrate_kbps(), config.gop_size().max(1))
                        {
                            warn!(
                                "{} DMA reconfigure failed, using copy encoder: {}",
                                kind.name(),
                                error
                            );
                            capture.fallback(&config)?;
                            allow_dma = false;
                            pipeline.keyframe_requested.store(true, Ordering::Release);
                        }
                    }
                    CaptureEncoder::Copy(encoder) => {
                        pipeline.apply_cmd(encoder, PipelineCmd::SetBitrate { preset })?
                    }
                }
            }
        }

        if active.is_none() {
            match open_capture_stream_for_retry(
                &device,
                config.resolution,
                config.input_format,
                capture_fps,
                buffer_count.max(2),
                Duration::from_secs(2),
                bridge.clone(),
                config.control_mode,
                is_device_lost_message,
            ) {
                CaptureOpenResult::Opened(mut stream) => {
                    if stream.resolution() != config.resolution
                        || stream.format() != config.input_format
                    {
                        *pipeline.pending_sync_geometry.lock() =
                            Some((stream.resolution(), stream.format()));
                        break;
                    }
                    if config.control_mode == VideoControlMode::SourceFollowing {
                        if let Some(fps) = stream.source_fps() {
                            capture_fps = fps
                                .round()
                                .clamp(1.0, f64::from(crate::video::MAX_VIDEO_FPS))
                                as u32;
                        }
                    }
                    config.fps = capture_fps;
                    config.limit_encoder_fps(pipeline.h264_max_fps);
                    let prepared = if allow_dma {
                        match kind {
                            DmaKind::V4l2 => Some(prepare_v4l2(&mut stream, &mut config)),
                            #[cfg(feature = "rkmpp")]
                            DmaKind::Rkmpp if stream.supports_rkmpp_dmabuf() => {
                                Some(prepare(&stream, &config))
                            }
                            #[cfg(feature = "rkmpp")]
                            DmaKind::Rkmpp => None,
                        }
                    } else {
                        None
                    };
                    let encoder = match prepared {
                        Some(Ok(encoder)) => CaptureEncoder::Dma(encoder),
                        Some(Err(error)) => {
                            warn!(
                                "{} DMA setup failed, reopening capture for copy encoder: {}",
                                kind.name(),
                                error
                            );
                            allow_dma = false;
                            // DMA setup may have stopped and reallocated capture.
                            // Drop it before reopening the ordinary copy path.
                            drop(stream);
                            continue;
                        }
                        None => CaptureEncoder::Copy(Box::new(build_encoder_state(&config)?)),
                    };
                    let negotiated = match &encoder {
                        CaptureEncoder::Dma(encoder) => encoder.frame_interval(),
                        CaptureEncoder::Copy(_) => None,
                    };
                    frame_limiter = FrameRateLimiter::with_interval(
                        kind.limit_h264_frames(config.output_codec, pipeline.h264_max_fps)
                            .then_some(config.fps),
                        negotiated,
                    );
                    // Publish the source rate without replacing concurrent bitrate changes.
                    pipeline.config.blocking_write().fps = capture_fps;
                    active = Some(ActiveCapture {
                        encoder: Some(encoder),
                        stream,
                    });
                    pipeline.keyframe_requested.store(true, Ordering::Release);
                }
                CaptureOpenResult::NoSignal(status) => {
                    failures = failures.saturating_add(1);
                    let delay = policy.retry_delay(failures);
                    pipeline.notify_state(PipelineStateNotification::no_signal(
                        status,
                        Some(delay.as_millis() as u64),
                    ));
                    wait_for_source_change(&bridge, delay, || {
                        pipeline.running_flag.load(Ordering::Acquire)
                    });
                    continue;
                }
                CaptureOpenResult::DeviceLost(reason) => {
                    pipeline.mark_device_lost(reason);
                    break;
                }
                CaptureOpenResult::Fatal => break,
            }
        }

        let capture = active.as_mut().expect("opened capture");
        if pipeline.snapshot_slot.pending() {
            let mut raw = Vec::new();
            if let Ok(meta) = capture.stream.next_into(&mut raw) {
                raw.truncate(meta.bytes_used);
                if meta.bytes_used >= MIN_CAPTURE_FRAME_SIZE {
                    pipeline.snapshot_slot.publish(&VideoFrame::from_vec(
                        raw,
                        capture.stream.resolution(),
                        capture.stream.format(),
                        capture.stream.stride(),
                        meta.sequence,
                    ));
                }
            }
            continue;
        }
        let reservations = pipeline.reserve_outputs();
        let result = if reservations.as_ref().is_none_or(Vec::is_empty) {
            match capture.encoder.as_mut().expect("active encoder") {
                CaptureEncoder::Dma(encoder) => match encoder {
                    DmaEncoder::V4l2(_) => capture.stream.with_next_v4l2_dmabuf(|_, _| ()),
                    #[cfg(feature = "rkmpp")]
                    DmaEncoder::Rkmpp(_) => capture.stream.with_next_dmabuf(|_, _, _| ()),
                }
                .map(|_| Ok(Vec::new())),
                CaptureEncoder::Copy(_) => {
                    let mut raw = buffer_pool.take(0);
                    let result = capture.stream.next_into(&mut raw).map(|_| Ok(Vec::new()));
                    buffer_pool.put(raw);
                    result
                }
            }
        } else {
            match capture.encoder.as_mut().expect("active encoder") {
                CaptureEncoder::Dma(encoder) => {
                    let result = match encoder {
                        DmaEncoder::V4l2(encoder) => {
                            capture.stream.with_next_v4l2_dmabuf(|index, bytes_used| {
                                if !frame_limiter.allow(Instant::now()) {
                                    return Ok(None);
                                }
                                let pts = pipeline.pts_ms();
                                let keyframe =
                                    pipeline.keyframe_requested.swap(false, Ordering::AcqRel);
                                encoder
                                    .encode(index, bytes_used, pts, keyframe)
                                    .map(|packet| Some((pts, packet)))
                            })
                        }
                        #[cfg(feature = "rkmpp")]
                        DmaEncoder::Rkmpp(encoder) => {
                            capture
                                .stream
                                .with_next_dmabuf(|index, bytes_used, fresh_fd| {
                                    if !frame_limiter.allow(Instant::now()) {
                                        return Ok(None);
                                    }
                                    let pts = pipeline.pts_ms();
                                    let keyframe =
                                        pipeline.keyframe_requested.swap(false, Ordering::AcqRel);
                                    // SAFETY: the capture lease holds this DMA buffer until MPP finishes.
                                    unsafe {
                                        encoder.encode(index, bytes_used, fresh_fd, pts, keyframe)
                                    }
                                    .map(|packet| Some((pts, packet)))
                                })
                        }
                    };
                    result.map(|(_, packet)| {
                        packet
                            .map(|packet| {
                                let Some((pts, packet)) = packet else {
                                    return Vec::new();
                                };
                                let data = Bytes::from(packet);
                                let is_keyframe = match config.output_codec {
                                    VideoEncoderType::H264 => h264_bitstream::is_keyframe(&data),
                                    VideoEncoderType::H265 => h265_bitstream::is_keyframe(&data),
                                    _ => false,
                                };
                                let (data, is_keyframe) = pipeline.inspect_and_parameterize_packet(
                                    config.output_codec,
                                    data,
                                    is_keyframe,
                                );
                                vec![EncodedVideoFrame {
                                    data,
                                    pts_ms: pts,
                                    is_keyframe,
                                    sequence: pipeline.sequence.fetch_add(1, Ordering::Relaxed) + 1,
                                    duration: frame_limiter.interval().unwrap_or_else(|| {
                                        Duration::from_secs(1) / config.fps.max(1)
                                    }),
                                    codec: config.output_codec,
                                }]
                            })
                            .map_err(AppError::VideoError)
                    })
                }
                CaptureEncoder::Copy(encoder) => {
                    let mut raw = buffer_pool.take(0);
                    capture.stream.next_into(&mut raw).map(|meta| {
                        if !frame_limiter.allow(Instant::now()) {
                            buffer_pool.put(raw);
                            return Ok(Vec::new());
                        }
                        let frame = VideoFrame::from_pooled(
                            Arc::new(FrameBuffer::new(raw, Some(buffer_pool.clone()))),
                            config.resolution,
                            config.input_format,
                            capture.stream.stride(),
                            meta.sequence,
                        );
                        pipeline.encode_frame_sync(encoder, &frame)
                    })
                }
            }
        };

        match result {
            Ok(Ok(frames)) => {
                failures = 0;
                pipeline.notify_state(PipelineStateNotification::streaming(
                    config.resolution,
                    config.input_format,
                    capture_fps,
                ));
                fps_frames += frames.len() as u32;
                pipeline.broadcast_encoded_batch(
                    frames.into_iter().map(Arc::new).collect::<Vec<_>>().into(),
                    reservations.unwrap_or_default(),
                );
            }
            Ok(Err(error)) => {
                if matches!(capture.encoder, Some(CaptureEncoder::Dma(_))) {
                    warn!("{} DMA encode failed; disabling DMA for this pipeline and using copy encoder: {}", kind.name(), error);
                    capture.fallback(&config)?;
                    allow_dma = false;
                    pipeline.keyframe_requested.store(true, Ordering::Release);
                } else if errors.should_log("copy_encode") {
                    error!("Copy encode failed: {}", error);
                }
            }
            Err(CaptureReadError::Io(error)) if error.kind() == std::io::ErrorKind::WouldBlock => {
                continue
            }
            Err(CaptureReadError::Io(error))
                if error.kind() == std::io::ErrorKind::InvalidData && allow_dma =>
            {
                warn!(
                    "Unsupported {} DMA frame layout, using copy encoder: {}",
                    kind.name(),
                    error
                );
                capture.fallback(&config)?;
                allow_dma = false;
                pipeline.keyframe_requested.store(true, Ordering::Release);
            }
            Err(error) => {
                let mut status = SignalStatus::NoSignal;
                if let CaptureReadError::Io(ref io) = error {
                    if classify_capture_io_error(io) == CaptureIoErrorKind::DeviceLost
                        || is_device_lost_message(&io.to_string())
                    {
                        pipeline.mark_device_lost(io.to_string());
                        break;
                    }
                    if errors.should_log("capture") {
                        warn!("DMA capture recovery: {}", io);
                    }
                    status = capture_recovery_status(config.control_mode, io);
                }
                // ActiveCapture drops encoder/imports before the V4L2 stream.
                drop(active.take());
                failures = failures.saturating_add(1);
                let delay = policy.retry_delay(failures);
                pipeline.notify_state(PipelineStateNotification::no_signal(
                    status,
                    Some(delay.as_millis() as u64),
                ));
                if !matches!(error, CaptureReadError::SourceChanged) {
                    wait_for_source_change(&bridge, delay, || {
                        pipeline.running_flag.load(Ordering::Acquire)
                    });
                }
            }
        }
        if fps_start.elapsed() >= Duration::from_secs(1) {
            pipeline.stats.lock().current_fps =
                fps_frames as f32 / fps_start.elapsed().as_secs_f32();
            fps_frames = 0;
            fps_start = Instant::now();
        }
    }
    // Explicitly release in the worker before Completion publishes stopped.
    drop(active);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn v4l2_h264_uses_the_negotiated_frame_rate() {
        assert!(DmaKind::V4l2.limit_h264_frames(VideoEncoderType::H264, None));
        assert!(DmaKind::V4l2.limit_h264_frames(VideoEncoderType::H264, Some(30)));
        assert!(!DmaKind::V4l2.limit_h264_frames(VideoEncoderType::H265, Some(30)));
    }

    #[cfg(feature = "rkmpp")]
    #[test]
    fn rkmpp_h264_is_limited_only_when_explicitly_requested() {
        assert!(!DmaKind::Rkmpp.limit_h264_frames(VideoEncoderType::H264, None));
        assert!(DmaKind::Rkmpp.limit_h264_frames(VideoEncoderType::H264, Some(30)));
        assert!(!DmaKind::Rkmpp.limit_h264_frames(VideoEncoderType::H265, Some(30)));
    }
}
