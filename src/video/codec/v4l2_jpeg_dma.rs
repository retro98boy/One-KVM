//! V4L2 JPEG encoder importing capture planes through DMA-BUF.

use std::fs::File;
use std::os::fd::{AsRawFd, OwnedFd};
use std::time::{Duration, Instant};

use nix::poll::PollFlags;
use v4l2r::bindings;
use v4l2r::ioctl::{
    self, BufferFlags, FormatFlags, FormatIterator, MemoryConsistency, PlaneMapping, QBufPlane,
    QBuffer, SelectionFlags, SelectionTarget, SelectionType,
};
use v4l2r::memory::{DmaBufHandle, MemoryType, MmapHandle};
use v4l2r::{Format, PlaneLayout, QueueType, Rect};

use super::mjpeg_v4l2::dequeue_buffer;
use super::v4l2_common::{jpeg_buffer_size, open_device, video_devices};
use super::v4l2_jpeg::{allocate_buffers, formats_for, jpeg_queues, set_quality, InputLayout};
use crate::video::capture::CaptureStream;

const TIMEOUT: Duration = Duration::from_secs(2);

fn compatible_layout(capture: &Format, encoder: &Format, layout: InputLayout) -> bool {
    let row_bytes = match layout {
        InputLayout::SemiPlanar { .. } => capture.width,
        InputLayout::Packed422 => match capture.width.checked_mul(2) {
            Some(width) => width,
            None => return false,
        },
    };
    encoder.pixelformat == capture.pixelformat
        && encoder.width == capture.width
        && encoder.height >= capture.height
        && !encoder.plane_fmt.is_empty()
        && encoder.plane_fmt.len() == capture.plane_fmt.len()
        && encoder
            .plane_fmt
            .iter()
            .zip(&capture.plane_fmt)
            .all(|(a, b)| {
                a.sizeimage != 0 && a.bytesperline >= row_bytes && a.bytesperline == b.bytesperline
            })
        && (!matches!(layout, InputLayout::SemiPlanar { split: false })
            || encoder.height == capture.height)
}

pub(crate) struct V4l2JpegDmaEncoder {
    fd: Option<File>,
    input: QueueType,
    output: QueueType,
    input_sizes: Vec<usize>,
    capture_buffers: Vec<Vec<(OwnedFd, usize)>>,
    output_buffers: Vec<Vec<PlaneMapping>>,
    input_streaming: bool,
    output_streaming: bool,
    quality: u32,
    quality_retry: Option<(u32, Instant)>,
}

struct PreparedBuffers {
    input_sizes: Vec<usize>,
    output_buffers: Vec<Vec<PlaneMapping>>,
    input_slots: usize,
}

struct EncodeAttempt<'a> {
    encoder: &'a mut V4l2JpegDmaEncoder,
    complete: bool,
}

impl Drop for EncodeAttempt<'_> {
    fn drop(&mut self) {
        if !self.complete {
            self.encoder.close();
        }
    }
}

impl V4l2JpegDmaEncoder {
    /// Probe equivalent capture and encoder formats before reallocating capture buffers.
    /// On error the caller must drop and reopen the capture stream.
    pub(crate) fn new(stream: &mut CaptureStream, quality: u32) -> Result<Self, String> {
        let mut last_error = "no compatible V4L2 JPEG DMA encoder found".to_string();
        for path in video_devices().map_err(|e| e.to_string())? {
            for &(fourcc, layout) in formats_for(stream.format()) {
                let planes = if matches!(layout, InputLayout::SemiPlanar { split: true }) {
                    2
                } else {
                    1
                };
                let capture = match stream.try_dma_format(fourcc, planes) {
                    Ok(format) => format,
                    Err(_) => continue,
                };
                let mut fd = match open_device(&path) {
                    Ok(fd) => fd,
                    Err(_) => continue,
                };
                let (input, output, coded) = match jpeg_queues(&fd) {
                    Ok(queues) => queues,
                    Err(_) => continue,
                };
                if input == QueueType::VideoOutput && planes != 1 {
                    continue;
                }
                match Self::prepare(
                    &mut fd,
                    (input, output, coded),
                    &capture,
                    layout,
                    quality,
                    stream.dma_buffer_count(),
                ) {
                    Ok(prepared) => {
                        let capture_buffers =
                            stream.export_dma_planes(&capture, &prepared.input_sizes)?;
                        if capture_buffers.len() > prepared.input_slots {
                            return Err("not enough JPEG DMA input slots".into());
                        }
                        tracing::info!(
                            "MJPEG: V4L2 JPEG DMA-BUF encoder {} input {} ({} planes)",
                            path.display(),
                            String::from_utf8_lossy(&fourcc),
                            planes
                        );
                        return Ok(Self {
                            fd: Some(fd),
                            input,
                            output,
                            input_sizes: prepared.input_sizes,
                            capture_buffers,
                            output_buffers: prepared.output_buffers,
                            input_streaming: false,
                            output_streaming: false,
                            quality,
                            quality_retry: None,
                        });
                    }
                    Err(error) => {
                        tracing::debug!(
                            "JPEG DMA encoder {} unsuitable: {}",
                            path.display(),
                            error
                        );
                        last_error = error;
                    }
                }
            }
        }
        Err(last_error)
    }

    fn prepare(
        fd: &mut File,
        queues: (QueueType, QueueType, v4l2r::PixelFormat),
        capture: &Format,
        layout: InputLayout,
        quality: u32,
        capture_buffers: usize,
    ) -> Result<PreparedBuffers, String> {
        let (input, output, coded) = queues;
        let output_size =
            jpeg_buffer_size(capture.width, capture.height).ok_or("JPEG buffer size overflow")?;
        let coded_request = Format {
            width: capture.width,
            height: capture.height,
            pixelformat: coded,
            plane_fmt: vec![PlaneLayout {
                bytesperline: 0,
                sizeimage: output_size,
            }],
        };
        let coded_actual: Format =
            ioctl::s_fmt(fd, (output, &coded_request)).map_err(|e| e.to_string())?;
        if coded_actual.pixelformat != coded || coded_actual.plane_fmt.len() != 1 {
            return Err("JPEG output negotiation failed".into());
        }
        // Some encoders expose their raw formats only after selecting JPEG.
        if !FormatIterator::new(fd, input).any(|f| {
            f.pixelformat == capture.pixelformat && !f.flags.contains(FormatFlags::EMULATED)
        }) {
            return Err("raw input format is unsupported".into());
        }
        let request = Format {
            width: capture.width,
            height: capture.height,
            pixelformat: capture.pixelformat,
            plane_fmt: vec![PlaneLayout::default(); capture.plane_fmt.len()],
        };
        let actual: Format = ioctl::s_fmt(fd, (input, &request)).map_err(|e| e.to_string())?;
        if !compatible_layout(capture, &actual, layout) {
            return Err("capture and JPEG encoder plane layouts differ".into());
        }
        if actual.height != capture.height {
            let requested = Rect::new(0, 0, capture.width, capture.height);
            let crop: Rect = ioctl::s_selection(
                fd,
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
        let coded_actual: Format = ioctl::g_fmt(fd, output).map_err(|e| e.to_string())?;
        if coded_actual.width != capture.width || coded_actual.height != capture.height {
            return Err("JPEG output dimensions differ from capture".into());
        }
        set_quality(fd, quality)?;
        let requested_slots =
            u32::try_from(capture_buffers).map_err(|_| "too many capture buffers")?;
        let slots: usize = ioctl::reqbufs(
            fd,
            input,
            MemoryType::DmaBuf,
            requested_slots,
            MemoryConsistency::empty(),
        )
        .map_err(|e| e.to_string())?;
        if slots < capture_buffers {
            return Err("not enough JPEG DMA input slots".into());
        }
        let output_buffers = allocate_buffers(fd, output, 3)?;
        let sizes = actual
            .plane_fmt
            .iter()
            .map(|p| p.sizeimage as usize)
            .collect();
        Ok(PreparedBuffers {
            input_sizes: sizes,
            output_buffers,
            input_slots: slots,
        })
    }

    pub(crate) fn set_quality(&mut self, quality: u32) -> Result<(), String> {
        const QUALITY_RETRY_DELAY: Duration = Duration::from_secs(1);
        if self.quality == quality {
            self.quality_retry = None;
            return Ok(());
        }
        if self
            .quality_retry
            .is_some_and(|(failed, after)| failed == quality && Instant::now() < after)
        {
            return Ok(());
        }
        let fd = self.fd.as_ref().ok_or("JPEG encoder stopped")?;
        if let Err(error) = set_quality(fd, quality) {
            set_quality(fd, self.quality).map_err(|restore| {
                format!("JPEG quality change failed ({error}); restore failed: {restore}")
            })?;
            tracing::warn!(
                "Keeping JPEG DMA encoder at quality {}: {error}",
                self.quality
            );
            self.quality_retry = Some((quality, Instant::now() + QUALITY_RETRY_DELAY));
        } else {
            self.quality = quality;
            self.quality_retry = None;
        }
        Ok(())
    }

    fn queue_output(&self, fd: &File, index: usize) -> Result<(), String> {
        let mut buffer = QBuffer::<MmapHandle>::new(self.output, index as u32);
        for plane in self
            .output_buffers
            .get(index)
            .ok_or("invalid JPEG output index")?
        {
            let mut q = QBufPlane::new(0);
            q.0.length = u32::try_from(plane.len()).map_err(|_| "JPEG buffer too large")?;
            buffer.planes.push(q);
        }
        ioctl::qbuf::<_, ()>(fd, buffer).map_err(|e| e.to_string())
    }

    pub(crate) fn encode(&mut self, index: usize) -> Result<Vec<u8>, String> {
        let mut attempt = EncodeAttempt {
            encoder: self,
            complete: false,
        };
        let result = attempt.encoder.encode_inner(index);
        attempt.complete = result.is_ok();
        result
    }

    fn encode_inner(&mut self, index: usize) -> Result<Vec<u8>, String> {
        let fd = self.fd.as_ref().ok_or("JPEG encoder stopped")?;
        let planes = self
            .capture_buffers
            .get(index)
            .ok_or("invalid capture index")?;
        if !self.output_streaming {
            for i in 0..self.output_buffers.len() {
                self.queue_output(fd, i)?;
            }
            ioctl::streamon(fd, self.output).map_err(|e| e.to_string())?;
            self.output_streaming = true;
            ioctl::streamon(fd, self.input).map_err(|e| e.to_string())?;
            self.input_streaming = true;
        }
        // Keep each capture buffer on a fixed slot so vb2 can reuse its DMA mapping.
        let mut input = QBuffer::<DmaBufHandle<File>>::new(self.input, index as u32);
        input.field = bindings::v4l2_field_V4L2_FIELD_NONE;
        for ((dma, length), &size) in planes.iter().zip(&self.input_sizes) {
            if size > *length {
                return Err("capture plane is too small".into());
            }
            let mut plane = QBufPlane::new(size);
            plane.0.length = u32::try_from(*length).map_err(|_| "capture plane too large")?;
            plane.0.m.fd = dma.as_raw_fd();
            input.planes.push(plane);
        }
        ioctl::qbuf::<_, ()>(fd, input).map_err(|e| e.to_string())?;
        let deadline = Instant::now() + TIMEOUT;
        let coded = dequeue_buffer(
            fd,
            self.output,
            MemoryType::Mmap,
            deadline,
            PollFlags::POLLIN,
        )?;
        let consumed = dequeue_buffer(
            fd,
            self.input,
            MemoryType::DmaBuf,
            deadline,
            PollFlags::POLLOUT,
        )?;
        if consumed.index() as usize != index
            || (consumed.flags() | coded.flags()).contains(BufferFlags::ERROR)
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
            .and_then(|p| p.first())
            .and_then(|data| data.get(start..end))
            .filter(|data| !data.is_empty())
            .ok_or("invalid JPEG output length")?
            .to_vec();
        if !crate::video::VideoFrame::is_valid_jpeg_bytes(&bytes) {
            return Err("encoder did not produce a complete JPEG".into());
        }
        self.queue_output(fd, index)?;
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
            self.input_streaming = false;
            self.output_streaming = false;
            self.output_buffers.clear();
            self.capture_buffers.clear();
        }
    }
}
impl Drop for V4l2JpegDmaEncoder {
    fn drop(&mut self) {
        self.close();
    }
}
