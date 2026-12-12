//! Helpers shared by V4L2 memory-to-memory encoders.

use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use v4l2r::bindings;

v4l2r::nix::ioctl_readwrite!(vidioc_s_ctrl, b'V', 28, bindings::v4l2_control);

pub(super) fn video_devices() -> io::Result<Vec<PathBuf>> {
    let mut devices: Vec<_> = fs::read_dir("/sys/class/video4linux")?
        .flatten()
        .map(|entry| Path::new("/dev").join(entry.file_name()))
        .collect();
    devices.sort();
    Ok(devices)
}

pub(super) fn open_device(path: &Path) -> io::Result<File> {
    OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NONBLOCK)
        .open(path)
}

pub(super) fn set_control(fd: &File, id: u32, value: i32) -> io::Result<()> {
    let mut control = bindings::v4l2_control { id, value };
    // SAFETY: the descriptor is open and control points to a valid V4L2 control.
    unsafe { vidioc_s_ctrl(fd.as_raw_fd(), &mut control) }
        .map(|_| ())
        .map_err(io::Error::from)
}

pub(crate) fn dmabuf_enabled() -> bool {
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var("ONE_KVM_V4L2_DMABUF").as_deref() != Ok("0"))
}
