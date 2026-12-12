//! V4L2 stateful H.264 encoder importing capture buffers through DMA-BUF.

use std::fs::File;
use std::os::fd::{AsRawFd, OwnedFd};
use std::time::{Duration, Instant};

use nix::poll::PollFlags;
use v4l2r::bindings;
use v4l2r::ioctl::{
    self, BufferFlags, Capabilities, Capability, FormatFlags, FormatIterator, MemoryConsistency,
    PlaneMapping, QBufPlane, QBuffer, QueryBuffer,
};
use v4l2r::memory::{DmaBufHandle, MemoryType, MmapHandle};
use v4l2r::{Format, PlaneLayout, QueueType};

use super::mjpeg_v4l2::{buffer_timestamp_us, dequeue_buffer};
use super::v4l2_common::{open_device, set_control, video_devices};
use crate::config::BitratePreset;
use crate::error::{AppError, Result};
use crate::video::capture::CaptureStream;

const TIMEOUT: Duration = Duration::from_secs(2);

fn dma_error(error: impl std::fmt::Display) -> AppError {
    AppError::VideoError(format!("V4L2 DMA-BUF encoder: {error}"))
}

fn set_output_colorimetry(
    request: &mut bindings::v4l2_format,
    input: QueueType,
    colorspace: u32,
    encoding: u32,
    quantization: u32,
    transfer: u32,
) -> Result<()> {
    if request.type_ != input as u32 {
        return Err(dma_error("encoder format queue does not match"));
    }
    // SAFETY: the format was initialized for the checked OUTPUT queue type.
    unsafe {
        match input {
            QueueType::VideoOutput => {
                let pix = &mut request.fmt.pix;
                pix.colorspace = colorspace;
                pix.__bindgen_anon_1.ycbcr_enc = encoding;
                pix.quantization = quantization;
                pix.xfer_func = transfer;
            }
            QueueType::VideoOutputMplane => {
                let pix = &mut request.fmt.pix_mp;
                pix.colorspace = colorspace;
                pix.__bindgen_anon_1.ycbcr_enc = u8::try_from(encoding).map_err(dma_error)?;
                pix.quantization = u8::try_from(quantization).map_err(dma_error)?;
                pix.xfer_func = u8::try_from(transfer).map_err(dma_error)?;
            }
            _ => return Err(dma_error("unsupported encoder input queue")),
        }
    }
    Ok(())
}

fn negotiated_interval(parm: &bindings::v4l2_streamparm) -> Option<Duration> {
    if parm.type_ != QueueType::VideoOutput as u32
        && parm.type_ != QueueType::VideoOutputMplane as u32
    {
        return None;
    }
    // SAFETY: S_PARM returned an OUTPUT queue and initialized its output member.
    let output = unsafe { parm.parm.output };
    let interval = output.timeperframe;
    if output.capability & bindings::V4L2_CAP_TIMEPERFRAME == 0
        || interval.numerator == 0
        || interval.denominator == 0
    {
        return None;
    }
    let nanos =
        (u64::from(interval.numerator) * 1_000_000_000).div_ceil(u64::from(interval.denominator));
    Some(Duration::from_nanos(nanos))
}

fn target_interval(fps: u32, negotiated: Option<Duration>) -> Duration {
    let requested = Duration::from_secs(1) / fps.max(1);
    negotiated.map_or(requested, |interval| requested.max(interval))
}

fn interval_fps(interval: Duration) -> u32 {
    (1.0 / interval.as_secs_f64())
        .round()
        .clamp(1.0, f64::from(crate::video::MAX_VIDEO_FPS)) as u32
}

pub(crate) struct V4l2DmaEncoder {
    fd: Option<File>,
    input: QueueType,
    output: QueueType,
    output_buffers: Vec<PlaneMapping>,
    capture_buffers: Vec<(OwnedFd, usize)>,
    input_size: usize,
    frame_interval: Duration,
    input_streaming: bool,
    output_streaming: bool,
}

// If encoding fails or unwinds after QBUF, stop the encoder before the
// caller's capture-buffer lease can requeue the shared allocation.
struct EncodeAttempt<'a> {
    encoder: &'a mut V4l2DmaEncoder,
    complete: bool,
}

impl Drop for EncodeAttempt<'_> {
    fn drop(&mut self) {
        if !self.complete {
            self.encoder.close();
        }
    }
}

impl V4l2DmaEncoder {
    /// Discover stateful V4L2 M2M encoders by their advertised capabilities,
    /// not by driver name. Only identical single-memory-plane layouts qualify.
    pub(crate) fn new(
        stream: &mut CaptureStream,
        fps: u32,
        bitrate: BitratePreset,
    ) -> Result<Self> {
        let devices = video_devices().map_err(dma_error)?;
        let mut last_error = dma_error("no compatible V4L2 H.264 encoder found");
        for path in devices {
            let mut fd = match open_device(&path) {
                Ok(fd) => fd,
                Err(_) => continue,
            };
            let Ok(cap): std::result::Result<Capability, _> = ioctl::querycap(&fd) else {
                continue;
            };
            let caps = cap.device_caps();
            let (input, output) = if caps.contains(Capabilities::VIDEO_M2M_MPLANE) {
                (QueueType::VideoOutputMplane, QueueType::VideoCaptureMplane)
            } else if caps.contains(Capabilities::VIDEO_M2M) {
                (QueueType::VideoOutput, QueueType::VideoCapture)
            } else {
                continue;
            };
            if !caps.contains(Capabilities::STREAMING) {
                continue;
            }
            let raw = stream.format().to_v4l2r();
            if !FormatIterator::new(&fd, input)
                .any(|f| f.pixelformat == raw && !f.flags.contains(FormatFlags::EMULATED))
                || !FormatIterator::new(&fd, output).any(|f| {
                    f.pixelformat == b"H264".into() && !f.flags.contains(FormatFlags::EMULATED)
                })
            {
                continue;
            }
            match Self::open(&mut fd, input, output, stream, fps, bitrate) {
                Ok((input_size, output_buffers, input_slots, frame_interval)) => {
                    // Once capture reallocation begins a failure requires the
                    // caller to drop and reopen the capture stream for fallback.
                    let capture_buffers = stream.export_v4l2_dmabufs(input_size)?;
                    if capture_buffers.len() > input_slots {
                        return Err(dma_error("not enough DMA input slots for capture buffers"));
                    }
                    tracing::info!(
                        "V4L2 DMA-BUF encoder {} ({}) input size {}",
                        path.display(),
                        cap.driver,
                        input_size
                    );
                    return Ok(Self {
                        fd: Some(fd),
                        input,
                        output,
                        output_buffers,
                        capture_buffers,
                        input_size,
                        frame_interval,
                        input_streaming: false,
                        output_streaming: false,
                    });
                }
                Err(error) => {
                    tracing::debug!("V4L2 encoder {} unsuitable: {}", path.display(), error);
                    last_error = error;
                }
            }
        }
        Err(last_error)
    }

    fn open(
        fd: &mut File,
        input: QueueType,
        output: QueueType,
        stream: &CaptureStream,
        fps: u32,
        bitrate: BitratePreset,
    ) -> Result<(usize, Vec<PlaneMapping>, usize, Duration)> {
        let resolution = stream.resolution();
        let raw = Format {
            width: resolution.width,
            height: resolution.height,
            pixelformat: stream.format().to_v4l2r(),
            plane_fmt: vec![PlaneLayout {
                bytesperline: stream.stride(),
                sizeimage: 0,
            }],
        };
        let mut request = bindings::v4l2_format::try_from((input, &raw)).map_err(dma_error)?;
        let (colorspace, encoding, quantization, transfer) =
            stream.v4l2_colorimetry().map_err(dma_error)?;
        set_output_colorimetry(
            &mut request,
            input,
            colorspace,
            encoding,
            quantization,
            transfer,
        )?;
        let negotiated: Format = ioctl::s_fmt(fd, request).map_err(dma_error)?;
        if negotiated.pixelformat != raw.pixelformat
            || negotiated.width != raw.width
            || negotiated.height != raw.height
            || negotiated.plane_fmt.len() != 1
            || negotiated.plane_fmt[0].bytesperline != stream.stride()
            || negotiated.plane_fmt[0].sizeimage == 0
        {
            return Err(dma_error("capture and encoder image layouts differ"));
        }
        let coded = Format {
            pixelformat: b"H264".into(),
            plane_fmt: Vec::new(),
            ..raw
        };
        let actual: Format = ioctl::s_fmt(fd, (output, &coded)).map_err(dma_error)?;
        if actual.pixelformat != coded.pixelformat
            || actual.width != coded.width
            || actual.height != coded.height
            || actual.plane_fmt.len() != 1
        {
            return Err(dma_error("could not negotiate H.264 output"));
        }
        // SAFETY: all-zero values are valid for this V4L2 request structure.
        let mut parm: bindings::v4l2_streamparm = unsafe { std::mem::zeroed() };
        parm.type_ = input as u32;
        parm.parm.output.timeperframe = bindings::v4l2_fract {
            numerator: 1,
            denominator: fps.max(1),
        };
        let driver_interval = match ioctl::s_parm::<_, bindings::v4l2_streamparm>(fd, parm) {
            Ok(parm) => match negotiated_interval(&parm) {
                Some(interval) => Some(interval),
                None => {
                    tracing::warn!("V4L2 encoder did not report a valid frame interval; using requested {fps} fps");
                    None
                }
            },
            Err(error) => {
                tracing::warn!("V4L2 encoder frame rate negotiation unavailable ({error}); using requested {fps} fps");
                None
            }
        };
        let frame_interval = target_interval(fps, driver_interval);
        let target_fps = interval_fps(frame_interval);
        tracing::info!(
            "V4L2 encoder frame rate: requested {fps} fps, negotiated {:?}, target {target_fps} fps",
            driver_interval
        );
        if driver_interval.is_some_and(|interval| interval < frame_interval) {
            tracing::warn!("V4L2 encoder negotiated a faster rate than requested; actual timestamps may differ from its nominal rate");
        }
        Self::set_optional_control(fd, bindings::V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 1);
        Self::set_optional_control(
            fd,
            bindings::V4L2_CID_MPEG_VIDEO_BITRATE,
            bitrate
                .bitrate_kbps()
                .saturating_mul(1000)
                .min(i32::MAX as u32) as i32,
        );
        Self::set_optional_control(
            fd,
            bindings::V4L2_CID_MPEG_VIDEO_GOP_SIZE,
            bitrate.gop_size(target_fps).max(1).min(i32::MAX as u32) as i32,
        );
        Self::set_optional_control(fd, bindings::V4L2_CID_MPEG_VIDEO_B_FRAMES, 0);
        Self::set_optional_control(
            fd,
            bindings::V4L2_CID_MPEG_VIDEO_H264_PROFILE,
            bindings::v4l2_mpeg_video_h264_profile_V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE
                as i32,
        );
        Self::set_optional_control(
            fd,
            bindings::V4L2_CID_MPEG_VIDEO_HEADER_MODE,
            bindings::v4l2_mpeg_video_header_mode_V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME
                as i32,
        );
        Self::set_optional_control(fd, bindings::V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HEADER, 1);
        let capture_count = stream.dma_buffer_count();
        let requested_slots = u32::try_from(capture_count).map_err(dma_error)?;
        if requested_slots == 0 {
            return Err(dma_error("capture has no buffers"));
        }
        let slots: usize = ioctl::reqbufs(
            fd,
            input,
            MemoryType::DmaBuf,
            requested_slots,
            MemoryConsistency::empty(),
        )
        .map_err(dma_error)?;
        let count: usize =
            ioctl::reqbufs(fd, output, MemoryType::Mmap, 3, MemoryConsistency::empty())
                .map_err(dma_error)?;
        if slots < capture_count {
            return Err(dma_error("not enough DMA input slots for capture buffers"));
        }
        if count == 0 {
            return Err(dma_error("driver allocated no encoder buffers"));
        }
        let mut output_buffers = Vec::with_capacity(count);
        for index in 0..count {
            let buffer: QueryBuffer = ioctl::querybuf(fd, output, index).map_err(dma_error)?;
            let [plane] = buffer.planes.as_slice() else {
                return Err(dma_error("unexpected coded plane count"));
            };
            output_buffers
                .push(ioctl::mmap(fd, plane.mem_offset, plane.length).map_err(dma_error)?);
        }
        Ok((
            negotiated.plane_fmt[0].sizeimage as usize,
            output_buffers,
            slots,
            frame_interval,
        ))
    }

    pub(crate) fn frame_interval(&self) -> Duration {
        self.frame_interval
    }

    pub(crate) fn fps(&self) -> u32 {
        interval_fps(self.frame_interval)
    }

    fn set_optional_control(fd: &File, id: u32, value: i32) {
        if let Err(error) = set_control(fd, id, value) {
            tracing::debug!("Optional V4L2 control {id:#x} unavailable: {error}");
        }
    }
    pub(crate) fn reconfigure(
        &mut self,
        bitrate_kbps: u32,
        gop: u32,
    ) -> std::result::Result<(), String> {
        let fd = self.fd.as_ref().ok_or("encoder stopped")?;
        set_control(
            fd,
            bindings::V4L2_CID_MPEG_VIDEO_BITRATE,
            bitrate_kbps.saturating_mul(1000).min(i32::MAX as u32) as i32,
        )
        .map_err(|e| e.to_string())?;
        set_control(
            fd,
            bindings::V4L2_CID_MPEG_VIDEO_GOP_SIZE,
            gop.max(1).min(i32::MAX as u32) as i32,
        )
        .map_err(|e| e.to_string())?;
        Ok(())
    }
    fn queue_bitstream(&self, fd: &File, index: usize) -> Result<()> {
        let mut buf = QBuffer::<MmapHandle>::new(self.output, index as u32);
        let mut plane = QBufPlane::new(0);
        plane.0.length = self.output_buffers[index].len() as u32;
        buf.planes.push(plane);
        ioctl::qbuf::<_, ()>(fd, buf).map_err(dma_error)
    }
    pub(crate) fn encode(
        &mut self,
        index: usize,
        bytes_used: usize,
        pts_ms: i64,
        keyframe: bool,
    ) -> std::result::Result<Vec<u8>, String> {
        let mut attempt = EncodeAttempt {
            encoder: self,
            complete: false,
        };
        let result = attempt
            .encoder
            .encode_inner(index, bytes_used, pts_ms, keyframe);
        attempt.complete = result.is_ok();
        result.map_err(|error| error.to_string())
    }
    fn encode_inner(
        &mut self,
        index: usize,
        bytes_used: usize,
        pts_ms: i64,
        keyframe: bool,
    ) -> Result<Vec<u8>> {
        let fd = self
            .fd
            .as_ref()
            .ok_or_else(|| dma_error("encoder stopped"))?;
        let (dma_fd, size) = self
            .capture_buffers
            .get(index)
            .ok_or_else(|| dma_error("invalid capture buffer index"))?;
        if bytes_used > *size || self.input_size > *size {
            return Err(dma_error("capture payload exceeds allocation"));
        }
        if !self.output_streaming {
            for i in 0..self.output_buffers.len() {
                self.queue_bitstream(fd, i)?;
            }
            ioctl::streamon(fd, self.output).map_err(dma_error)?;
            self.output_streaming = true;
            ioctl::streamon(fd, self.input).map_err(dma_error)?;
            self.input_streaming = true;
        }
        if keyframe {
            Self::set_optional_control(fd, bindings::V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0);
        }
        // Use the same slot for each capture allocation so vb2 can retain its DMA mapping.
        let input_index = u32::try_from(index).map_err(dma_error)?;
        let mut input = QBuffer::<DmaBufHandle<File>>::new(self.input, input_index)
            .set_timestamp((pts_ms / 1000) as _, ((pts_ms % 1000) * 1000) as _);
        input.flags.insert(BufferFlags::TIMESTAMP_COPY);
        input.field = bindings::v4l2_field_V4L2_FIELD_NONE;
        let mut plane = QBufPlane::new(self.input_size.max(bytes_used));
        plane.0.length = *size as u32;
        plane.0.m.fd = dma_fd.as_raw_fd();
        input.planes.push(plane);
        ioctl::qbuf::<_, ()>(fd, input).map_err(dma_error)?;
        let deadline = Instant::now() + TIMEOUT;
        let bitstream = dequeue_buffer(
            fd,
            self.output,
            MemoryType::Mmap,
            deadline,
            PollFlags::POLLIN,
        )
        .map_err(dma_error)?;
        let consumed = dequeue_buffer(
            fd,
            self.input,
            MemoryType::DmaBuf,
            deadline,
            PollFlags::POLLOUT,
        )
        .map_err(dma_error)?;
        // This synchronous path requires a complete frame with the submitted timestamp;
        // separate header buffers or delayed output fall back to the copy encoder.
        if consumed.index() != input_index
            || (consumed.flags() | bitstream.flags()).contains(BufferFlags::ERROR)
            || buffer_timestamp_us(&bitstream) != pts_ms as u64 * 1000
        {
            return Err(dma_error("unexpected encoder completion"));
        }
        let output_index = bitstream.index() as usize;
        let plane = bitstream
            .planes_iter()
            .next()
            .ok_or_else(|| dma_error("missing encoded plane"))?;
        let start = plane.data_offset.copied().unwrap_or(0) as usize;
        let end = *plane.bytesused as usize;
        let bytes = self
            .output_buffers
            .get(output_index)
            .and_then(|m| m.get(start..end))
            .filter(|b| !b.is_empty())
            .ok_or_else(|| dma_error("invalid H.264 payload"))?
            .to_vec();
        self.queue_bitstream(fd, output_index)?;
        Ok(bytes)
    }
    fn close(&mut self) {
        if let Some(fd) = self.fd.take() {
            if self.input_streaming {
                let _ = ioctl::streamoff(&fd, self.input);
            }
            if self.output_streaming {
                let _ = ioctl::streamoff(&fd, self.output);
            }
            self.output_buffers.clear();
            self.capture_buffers.clear();
        }
    }
}
impl Drop for V4l2DmaEncoder {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_negotiated_queue_and_fractional_interval() {
        // SAFETY: zero is a valid initial representation of this V4L2 structure.
        let mut parm: bindings::v4l2_streamparm = unsafe { std::mem::zeroed() };
        parm.type_ = QueueType::VideoOutput as u32;
        parm.parm.output.capability = bindings::V4L2_CAP_TIMEPERFRAME;
        parm.parm.output.timeperframe = bindings::v4l2_fract {
            numerator: 1001,
            denominator: 30000,
        };
        assert_eq!(
            negotiated_interval(&parm),
            Some(Duration::from_nanos(33_366_667))
        );
        parm.parm.output.timeperframe.denominator = 0;
        assert_eq!(negotiated_interval(&parm), None);
        parm.type_ = QueueType::VideoCapture as u32;
        assert_eq!(negotiated_interval(&parm), None);
    }
}
