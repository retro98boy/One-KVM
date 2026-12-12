//! V4L2 memory-to-memory JPEG encoding for raw capture frames.

use std::fs::File;
use std::path::Path;
use std::sync::OnceLock;
use std::time::{Duration, Instant};

use nix::poll::PollFlags;
use v4l2r::bindings;
use v4l2r::ioctl::{
    self, BufferFlags, Capabilities, Capability, FormatFlags, FormatIterator, MemoryConsistency,
    PlaneMapping, QBufPlane, QBuffer, QueryBuffer, SelectionFlags, SelectionTarget, SelectionType,
};
use v4l2r::memory::{MemoryType, MmapHandle};
use v4l2r::{Format, PlaneLayout, QueueType, Rect};

use super::mjpeg_v4l2::dequeue_buffer;
use super::v4l2_common::{get_control, jpeg_buffer_size, open_device, set_control, video_devices};
use crate::video::format::{PixelFormat, Resolution};
use crate::video::VideoFrame;

const TIMEOUT: Duration = Duration::from_secs(2);

pub(super) fn jpeg_queues(fd: &File) -> Result<(QueueType, QueueType, v4l2r::PixelFormat), String> {
    let cap: Capability = ioctl::querycap(fd).map_err(|e| e.to_string())?;
    let caps = cap.device_caps();
    let (input, output) = if caps.contains(Capabilities::VIDEO_M2M_MPLANE) {
        (QueueType::VideoOutputMplane, QueueType::VideoCaptureMplane)
    } else if caps.contains(Capabilities::VIDEO_M2M) {
        (QueueType::VideoOutput, QueueType::VideoCapture)
    } else {
        return Err("not a V4L2 memory-to-memory device".into());
    };
    if !caps.contains(Capabilities::STREAMING) {
        return Err("V4L2 streaming is unsupported".into());
    }
    let coded = FormatIterator::new(fd, output)
        .find(|f| {
            (f.pixelformat == b"JPEG".into() || f.pixelformat == b"MJPG".into())
                && !f.flags.contains(FormatFlags::EMULATED)
        })
        .ok_or("no JPEG output format")?
        .pixelformat;
    Ok((input, output, coded))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum InputLayout {
    SemiPlanar { split: bool },
    Packed422,
}

pub(super) fn formats_for(format: PixelFormat) -> &'static [([u8; 4], InputLayout)] {
    use InputLayout::{Packed422, SemiPlanar};
    const NV12: [([u8; 4], InputLayout); 2] = [
        (*b"NV12", SemiPlanar { split: false }),
        (*b"NM12", SemiPlanar { split: true }),
    ];
    const NV21: [([u8; 4], InputLayout); 2] = [
        (*b"NV21", SemiPlanar { split: false }),
        (*b"NM21", SemiPlanar { split: true }),
    ];
    const YUYV: [([u8; 4], InputLayout); 1] = [(*b"YUYV", Packed422)];
    const UYVY: [([u8; 4], InputLayout); 1] = [(*b"UYVY", Packed422)];
    match format {
        PixelFormat::Nv12 => &NV12,
        PixelFormat::Nv21 => &NV21,
        PixelFormat::Yuyv => &YUYV,
        PixelFormat::Uyvy => &UYVY,
        _ => &[],
    }
}

pub(crate) struct V4l2JpegEncoder {
    fd: File,
    input: QueueType,
    output: QueueType,
    input_format: Format,
    layout: InputLayout,
    source_format: PixelFormat,
    source_resolution: Resolution,
    source_stride: u32,
    input_buffers: Vec<PlaneMapping>,
    output_buffers: Vec<Vec<PlaneMapping>>,
    input_streaming: bool,
    output_streaming: bool,
    usable: bool,
}

impl V4l2JpegEncoder {
    /// Advertised support only; the input layout and controls are checked when opened.
    pub(crate) fn available() -> bool {
        static AVAILABLE: OnceLock<bool> = OnceLock::new();
        *AVAILABLE.get_or_init(|| {
            video_devices()
                .unwrap_or_default()
                .into_iter()
                .any(|path| open_device(&path).is_ok_and(|fd| jpeg_queues(&fd).is_ok()))
        })
    }

    pub(crate) fn new(frame: &VideoFrame, quality: u32) -> Result<Self, String> {
        let formats = formats_for(frame.format);
        if formats.is_empty() {
            return Err(format!("unsupported input format {}", frame.format));
        }
        let mut last_error = "no compatible V4L2 JPEG encoder found".to_string();
        for device in video_devices().map_err(|e| e.to_string())? {
            if !open_device(&device).is_ok_and(|fd| jpeg_queues(&fd).is_ok()) {
                continue;
            }
            // Some drivers select the set of raw formats when the coded format
            // is set. Reopen for each attempt so unsuccessful probes are isolated.
            for &(raw, layout) in formats {
                match Self::open(&device, frame, quality, raw, layout) {
                    Ok(encoder) => {
                        tracing::info!(
                            "MJPEG: V4L2 JPEG encoder {} input {} ({:?}, CPU copy)",
                            device.display(),
                            String::from_utf8_lossy(&raw),
                            layout
                        );
                        return Ok(encoder);
                    }
                    Err(error) => {
                        tracing::debug!("JPEG encoder {} unsuitable: {}", device.display(), error);
                        last_error = format!("{}: {error}", device.display());
                    }
                }
            }
        }
        Err(last_error)
    }

    fn open(
        path: &Path,
        frame: &VideoFrame,
        quality: u32,
        raw: [u8; 4],
        layout: InputLayout,
    ) -> Result<Self, String> {
        let mut fd = open_device(path).map_err(|e| e.to_string())?;
        let (input, output, coded) = jpeg_queues(&fd)?;
        if input == QueueType::VideoOutput
            && matches!(layout, InputLayout::SemiPlanar { split: true })
        {
            return Err("unsupported V4L2 plane layout".into());
        }
        let resolution = frame.resolution;
        if resolution.width == 0
            || resolution.height == 0
            || !resolution.width.is_multiple_of(2)
            || (matches!(layout, InputLayout::SemiPlanar { .. })
                && !resolution.height.is_multiple_of(2))
        {
            return Err("unsupported JPEG input dimensions".into());
        }
        let output_size = jpeg_buffer_size(resolution.width, resolution.height)
            .ok_or("JPEG buffer size overflow")?;
        let coded_request = Format {
            width: resolution.width,
            height: resolution.height,
            pixelformat: coded,
            plane_fmt: vec![PlaneLayout {
                bytesperline: 0,
                sizeimage: output_size,
            }],
        };
        let actual_coded: Format =
            ioctl::s_fmt(&mut fd, (output, &coded_request)).map_err(|e| e.to_string())?;
        if actual_coded.pixelformat != coded || actual_coded.plane_fmt.len() != 1 {
            return Err("JPEG output negotiation failed".into());
        }
        if !FormatIterator::new(&fd, input)
            .any(|f| f.pixelformat == (&raw).into() && !f.flags.contains(FormatFlags::EMULATED))
        {
            return Err("raw input format is unsupported".into());
        }
        let plane_count = if matches!(layout, InputLayout::SemiPlanar { split: true }) {
            2
        } else {
            1
        };
        let raw_request = Format {
            width: resolution.width,
            height: resolution.height,
            pixelformat: (&raw).into(),
            plane_fmt: vec![PlaneLayout::default(); plane_count],
        };
        let actual: Format =
            ioctl::s_fmt(&mut fd, (input, &raw_request)).map_err(|e| e.to_string())?;
        if actual.pixelformat != raw_request.pixelformat
            || actual.plane_fmt.len() != plane_count
            || actual.width < resolution.width
            || actual.height < resolution.height
        {
            return Err("raw input negotiation failed".into());
        }
        validate_layout(&actual, layout, resolution, frame.stride)?;
        if actual.width != resolution.width || actual.height != resolution.height {
            let requested = Rect::new(0, 0, resolution.width, resolution.height);
            let crop: Rect = ioctl::s_selection(
                &fd,
                SelectionType::Output,
                SelectionTarget::Crop,
                requested,
                SelectionFlags::empty(),
            )
            .map_err(|e| format!("JPEG crop unsupported: {e}"))?;
            if crop != requested {
                return Err(format!("JPEG crop adjusted to {crop:?}"));
            }
        }
        let coded_after: Format = ioctl::g_fmt(&fd, output).map_err(|e| e.to_string())?;
        if coded_after.width != resolution.width || coded_after.height != resolution.height {
            return Err(format!(
                "JPEG output size {}x{} does not match {}x{}",
                coded_after.width, coded_after.height, resolution.width, resolution.height
            ));
        }
        set_quality(&fd, quality)?;
        let mut input_buffers = allocate_buffers(&fd, input, 1)?;
        let output_buffers = allocate_buffers(&fd, output, 3)?;
        let input_buffers = input_buffers.remove(0);
        Ok(Self {
            fd,
            input,
            output,
            input_format: actual,
            layout,
            source_format: frame.format,
            source_resolution: resolution,
            source_stride: frame.stride,
            input_buffers,
            output_buffers,
            input_streaming: false,
            output_streaming: false,
            usable: true,
        })
    }

    pub(crate) fn matches(&self, frame: &VideoFrame) -> bool {
        self.source_format == frame.format
            && self.source_resolution == frame.resolution
            && self.source_stride == frame.stride
    }

    pub(crate) fn set_quality(&mut self, quality: u32) -> Result<(), String> {
        set_quality(&self.fd, quality)?;
        Ok(())
    }

    pub(crate) fn encode(&mut self, frame: &VideoFrame) -> Result<Vec<u8>, String> {
        if !self.usable || !self.matches(frame) {
            return Err("JPEG encoder is stopped or the input format changed".into());
        }
        let result = self.encode_inner(frame);
        if result.is_err() {
            // A queued buffer must not be written until both queues are stopped.
            self.close();
        }
        result
    }

    fn encode_inner(&mut self, frame: &VideoFrame) -> Result<Vec<u8>, String> {
        copy_frame(
            frame,
            &self.input_format,
            self.layout,
            &mut self.input_buffers,
        )?;
        if !self.output_streaming {
            for i in 0..self.output_buffers.len() {
                self.queue_output(i)?;
            }
        }
        let mut input = QBuffer::<MmapHandle>::new(self.input, 0);
        input.field = bindings::v4l2_field_V4L2_FIELD_NONE;
        for (plane, layout) in self.input_buffers.iter().zip(&self.input_format.plane_fmt) {
            let mut q = QBufPlane::new(layout.sizeimage as usize);
            q.0.length = plane
                .len()
                .try_into()
                .map_err(|_| "JPEG input buffer too large")?;
            input.planes.push(q);
        }
        ioctl::qbuf::<_, ()>(&self.fd, input).map_err(|e| e.to_string())?;
        if !self.output_streaming {
            ioctl::streamon(&self.fd, self.output).map_err(|e| e.to_string())?;
            self.output_streaming = true;
            ioctl::streamon(&self.fd, self.input).map_err(|e| e.to_string())?;
            self.input_streaming = true;
        }
        let deadline = Instant::now() + TIMEOUT;
        let coded = dequeue_buffer(
            &self.fd,
            self.output,
            MemoryType::Mmap,
            deadline,
            PollFlags::POLLIN,
        )?;
        let consumed = dequeue_buffer(
            &self.fd,
            self.input,
            MemoryType::Mmap,
            deadline,
            PollFlags::POLLOUT,
        )?;
        if consumed.index() != 0 || (consumed.flags() | coded.flags()).contains(BufferFlags::ERROR)
        {
            return Err("JPEG encoder returned an invalid buffer".into());
        }
        let index = coded.index() as usize;
        let plane = coded.planes_iter().next().ok_or("missing JPEG plane")?;
        let start = plane.data_offset.copied().unwrap_or(0) as usize;
        let end = *plane.bytesused as usize;
        let bytes = self
            .output_buffers
            .get(index)
            .and_then(|planes| planes.first())
            .and_then(|data| data.get(start..end))
            .filter(|data| !data.is_empty())
            .ok_or("invalid JPEG output length")?
            .to_vec();
        if !VideoFrame::is_valid_jpeg_bytes(&bytes) {
            return Err("encoder did not produce a complete JPEG".into());
        }
        self.queue_output(index)?;
        Ok(bytes)
    }

    fn queue_output(&self, index: usize) -> Result<(), String> {
        let planes = self
            .output_buffers
            .get(index)
            .ok_or("invalid JPEG output index")?;
        let mut buffer = QBuffer::<MmapHandle>::new(self.output, index as u32);
        for plane in planes {
            let mut q = QBufPlane::new(0);
            q.0.length = plane
                .len()
                .try_into()
                .map_err(|_| "JPEG output buffer too large")?;
            buffer.planes.push(q);
        }
        ioctl::qbuf::<_, ()>(&self.fd, buffer).map_err(|e| e.to_string())
    }

    fn close(&mut self) {
        self.usable = false;
        if self.input_streaming {
            let _ = ioctl::streamoff(&self.fd, self.input);
            self.input_streaming = false;
        }
        if self.output_streaming {
            let _ = ioctl::streamoff(&self.fd, self.output);
            self.output_streaming = false;
        }
    }
}

impl Drop for V4l2JpegEncoder {
    fn drop(&mut self) {
        self.close();
    }
}

pub(super) fn set_quality(fd: &File, quality: u32) -> Result<(), String> {
    let id = bindings::V4L2_CID_JPEG_COMPRESSION_QUALITY;
    set_control(fd, id, quality as i32).map_err(|e| format!("JPEG quality control: {e}"))?;
    let actual = get_control(fd, id).map_err(|e| format!("JPEG quality readback: {e}"))?;
    if actual != quality as i32 {
        return Err(format!("JPEG quality {quality} adjusted to {actual}"));
    }
    Ok(())
}

pub(super) fn allocate_buffers(
    fd: &File,
    queue: QueueType,
    count: usize,
) -> Result<Vec<Vec<PlaneMapping>>, String> {
    let count: usize = ioctl::reqbufs(
        fd,
        queue,
        MemoryType::Mmap,
        count as u32,
        MemoryConsistency::empty(),
    )
    .map_err(|e| e.to_string())?;
    if count == 0 {
        return Err("JPEG encoder allocated no buffers".into());
    }
    (0..count)
        .map(|index| {
            let buffer: QueryBuffer =
                ioctl::querybuf(fd, queue, index).map_err(|e| e.to_string())?;
            buffer
                .planes
                .into_iter()
                .map(|plane| {
                    ioctl::mmap(fd, plane.mem_offset, plane.length).map_err(|e| e.to_string())
                })
                .collect()
        })
        .collect()
}

fn validate_layout(
    fmt: &Format,
    layout: InputLayout,
    resolution: Resolution,
    source_stride: u32,
) -> Result<(), String> {
    let width = resolution.width as usize;
    let min_source = match layout {
        InputLayout::SemiPlanar { .. } => width,
        InputLayout::Packed422 => width * 2,
    };
    if (source_stride as usize) < min_source {
        return Err("capture stride is too small".into());
    }
    let min_encoder = match layout {
        InputLayout::SemiPlanar { .. } => fmt.width as usize,
        InputLayout::Packed422 => fmt.width as usize * 2,
    };
    if fmt
        .plane_fmt
        .iter()
        .any(|plane| (plane.bytesperline as usize) < min_encoder || plane.sizeimage == 0)
    {
        return Err("JPEG encoder returned an invalid plane layout".into());
    }
    Ok(())
}

fn copy_rows(
    dst: &mut [u8],
    dst_stride: usize,
    dst_rows: usize,
    src: &[u8],
    src_stride: usize,
    dimensions: (usize, usize),
    repeat_bytes: usize,
) -> Result<(), String> {
    let (row_bytes, rows) = dimensions;
    if rows == 0
        || row_bytes == 0
        || repeat_bytes == 0
        || row_bytes < repeat_bytes
        || dst_stride < row_bytes
        || src_stride < row_bytes
        || dst_rows < rows
        || dst_stride
            .checked_mul(dst_rows)
            .is_none_or(|n| n > dst.len())
        || src_stride.checked_mul(rows).is_none_or(|n| n > src.len())
    {
        return Err("invalid raw image plane".into());
    }
    for y in 0..rows {
        let out = &mut dst[y * dst_stride..(y + 1) * dst_stride];
        out[..row_bytes].copy_from_slice(&src[y * src_stride..y * src_stride + row_bytes]);
        for x in row_bytes..dst_stride {
            out[x] = out[row_bytes - repeat_bytes + (x - row_bytes) % repeat_bytes];
        }
    }
    let last = (rows - 1) * dst_stride;
    for y in rows..dst_rows {
        dst.copy_within(last..last + dst_stride, y * dst_stride);
    }
    Ok(())
}

fn copy_frame(
    frame: &VideoFrame,
    fmt: &Format,
    layout: InputLayout,
    planes: &mut [PlaneMapping],
) -> Result<(), String> {
    match planes {
        [plane] => copy_frame_planes(frame, fmt, layout, &mut [plane.as_mut()]),
        [first, second] => {
            copy_frame_planes(frame, fmt, layout, &mut [first.as_mut(), second.as_mut()])
        }
        _ => Err("unsupported number of JPEG encoder input planes".into()),
    }
}

fn copy_frame_planes(
    frame: &VideoFrame,
    fmt: &Format,
    layout: InputLayout,
    planes: &mut [&mut [u8]],
) -> Result<(), String> {
    let width = frame.resolution.width as usize;
    let height = frame.resolution.height as usize;
    let source_stride = frame.stride as usize;
    let input = frame.data();
    match layout {
        InputLayout::Packed422 => {
            let [plane] = planes else {
                return Err("invalid packed JPEG planes".into());
            };
            copy_rows(
                plane,
                fmt.plane_fmt[0].bytesperline as usize,
                fmt.height as usize,
                input,
                source_stride,
                (width * 2, height),
                4,
            )
        }
        InputLayout::SemiPlanar { split } => {
            let source_y = source_stride
                .checked_mul(height)
                .ok_or("capture size overflow")?;
            if input.len() < source_y {
                return Err("truncated NV12 luma".into());
            }
            let (src_y, src_uv) = input.split_at(source_y);
            let y_stride = fmt.plane_fmt[0].bytesperline as usize;
            let y_len = y_stride
                .checked_mul(fmt.height as usize)
                .ok_or("JPEG plane size overflow")?;
            if split {
                if planes.len() != 2 {
                    return Err("invalid NV12M JPEG planes".into());
                }
                let (first, second) = planes.split_at_mut(1);
                copy_rows(
                    first[0],
                    y_stride,
                    fmt.height as usize,
                    src_y,
                    source_stride,
                    (width, height),
                    1,
                )?;
                copy_rows(
                    second[0],
                    fmt.plane_fmt[1].bytesperline as usize,
                    fmt.height as usize / 2,
                    src_uv,
                    source_stride,
                    (width, height / 2),
                    2,
                )
            } else {
                let [plane] = planes else {
                    return Err("invalid NV12 JPEG plane".into());
                };
                if plane.len() < y_len {
                    return Err("truncated NV12 JPEG plane".into());
                }
                let (dst_y, dst_uv) = plane.split_at_mut(y_len);
                copy_rows(
                    dst_y,
                    y_stride,
                    fmt.height as usize,
                    src_y,
                    source_stride,
                    (width, height),
                    1,
                )?;
                copy_rows(
                    dst_uv,
                    y_stride,
                    fmt.height as usize / 2,
                    src_uv,
                    source_stride,
                    (width, height / 2),
                    2,
                )
            }
        }
    }
}
