use std::path::{Path, PathBuf};
use tracing::debug;

use super::configfs::{
    create_dir, create_symlink, remove_dir, remove_file, write_bytes, write_file,
    write_file_if_exists,
};
use super::function::GadgetFunction;
use super::report_desc::{
    CONSUMER_CONTROL, KEYBOARD, KEYBOARD_WITH_LED, MOUSE_ABSOLUTE, MOUSE_RELATIVE,
};
use crate::error::{AppError, Result};

#[derive(Debug, Clone)]
pub enum HidFunctionType {
    Keyboard,
    MouseRelative,
    MouseAbsolute,
    ConsumerControl,
}

impl HidFunctionType {
    pub fn protocol(&self) -> u8 {
        match self {
            HidFunctionType::Keyboard => 1,
            HidFunctionType::MouseRelative => 2,
            HidFunctionType::MouseAbsolute => 2,
            HidFunctionType::ConsumerControl => 0,
        }
    }

    pub fn subclass(&self) -> u8 {
        match self {
            HidFunctionType::Keyboard => 1,
            HidFunctionType::MouseRelative => 1,
            HidFunctionType::MouseAbsolute => 0,
            HidFunctionType::ConsumerControl => 0,
        }
    }

    pub fn report_length(&self, _keyboard_leds: bool) -> u8 {
        match self {
            HidFunctionType::Keyboard => 8,
            HidFunctionType::MouseRelative => 4,
            HidFunctionType::MouseAbsolute => 6,
            HidFunctionType::ConsumerControl => 2,
        }
    }

    pub fn report_desc(&self, keyboard_leds: bool) -> &'static [u8] {
        match self {
            HidFunctionType::Keyboard => {
                if keyboard_leds {
                    KEYBOARD_WITH_LED
                } else {
                    KEYBOARD
                }
            }
            HidFunctionType::MouseRelative => MOUSE_RELATIVE,
            HidFunctionType::MouseAbsolute => MOUSE_ABSOLUTE,
            HidFunctionType::ConsumerControl => CONSUMER_CONTROL,
        }
    }
}

#[derive(Debug, Clone)]
pub struct HidFunction {
    instance: u8,
    func_type: HidFunctionType,
    name: String,
    keyboard_leds: bool,
}

impl HidFunction {
    pub fn keyboard(instance: u8, keyboard_leds: bool) -> Self {
        Self {
            instance,
            func_type: HidFunctionType::Keyboard,
            name: format!("hid.usb{}", instance),
            keyboard_leds,
        }
    }

    pub fn mouse_relative(instance: u8) -> Self {
        Self {
            instance,
            func_type: HidFunctionType::MouseRelative,
            name: format!("hid.usb{}", instance),
            keyboard_leds: false,
        }
    }

    pub fn mouse_absolute(instance: u8) -> Self {
        Self {
            instance,
            func_type: HidFunctionType::MouseAbsolute,
            name: format!("hid.usb{}", instance),
            keyboard_leds: false,
        }
    }

    pub fn consumer_control(instance: u8) -> Self {
        Self {
            instance,
            func_type: HidFunctionType::ConsumerControl,
            name: format!("hid.usb{}", instance),
            keyboard_leds: false,
        }
    }

    fn function_path(&self, gadget_path: &Path) -> PathBuf {
        gadget_path.join("functions").join(self.name())
    }

    pub fn device_path(&self) -> PathBuf {
        PathBuf::from(format!("/dev/hidg{}", self.instance))
    }
}

fn parse_dev_numbers(content: &str) -> Result<(u32, u32)> {
    let trimmed = content.trim();
    let (major_str, minor_str) = trimmed.split_once(':').ok_or_else(|| {
        AppError::Internal(format!("Invalid HID dev attribute format: '{}'", trimmed))
    })?;
    let major = major_str.trim().parse::<u32>().map_err(|e| {
        AppError::Internal(format!("Invalid HID major number '{}': {}", major_str, e))
    })?;
    let minor = minor_str.trim().parse::<u32>().map_err(|e| {
        AppError::Internal(format!("Invalid HID minor number '{}': {}", minor_str, e))
    })?;
    Ok((major, minor))
}

fn read_hid_dev_numbers(func_path: &Path) -> Result<(u32, u32)> {
    let dev_attr = func_path.join("dev");
    let content = std::fs::read_to_string(&dev_attr).map_err(|e| {
        AppError::Internal(format!(
            "Failed to read HID dev attribute {}: {}",
            dev_attr.display(),
            e
        ))
    })?;
    parse_dev_numbers(&content)
}

fn hid_device_path_for_minor(minor: u32) -> PathBuf {
    PathBuf::from(format!("/dev/hidg{}", minor))
}

pub(super) fn resolve_hid_device_path(func_path: &Path) -> Result<(PathBuf, u32, u32)> {
    let (major, minor) = read_hid_dev_numbers(func_path)?;
    Ok((hid_device_path_for_minor(minor), major, minor))
}

pub(super) struct CreatedHidNode {
    path: PathBuf,
    device: u64,
    inode: u64,
    rdev: u64,
}

#[cfg(target_os = "linux")]
pub(super) fn ensure_hid_device_node(
    path: &Path,
    major: u32,
    minor: u32,
) -> Result<Option<CreatedHidNode>> {
    use std::ffi::CString;
    use std::os::unix::ffi::OsStrExt;
    use std::os::unix::fs::{FileTypeExt, MetadataExt};

    let dev_t = libc::makedev(major, minor);
    let expected_rdev = dev_t as u64;
    let inspect = || -> Result<bool> {
        match std::fs::symlink_metadata(path) {
            Ok(meta) if meta.file_type().is_char_device() && meta.rdev() == expected_rdev => {
                Ok(true)
            }
            Ok(_) => Err(AppError::Internal(format!(
                "HID device node {} already exists with a different identity",
                path.display()
            ))),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
            Err(e) => Err(AppError::Internal(format!(
                "Failed to inspect HID device node {}: {}",
                path.display(),
                e
            ))),
        }
    };
    if inspect()? {
        return Ok(None);
    }

    let c_path = CString::new(path.as_os_str().as_bytes()).map_err(|e| {
        AppError::Internal(format!("Invalid HID device path {}: {}", path.display(), e))
    })?;
    // SAFETY: c_path is NUL-terminated and dev_t is a valid device number;
    // mknod is atomic and does not replace an existing node.
    let rc = unsafe { libc::mknod(c_path.as_ptr(), (libc::S_IFCHR | 0o600) as _, dev_t) };
    if rc != 0 {
        let err = std::io::Error::last_os_error();
        if err.kind() == std::io::ErrorKind::AlreadyExists && inspect()? {
            return Ok(None);
        }
        if err.kind() == std::io::ErrorKind::PermissionDenied
            || err.raw_os_error() == Some(libc::EROFS)
        {
            debug!(
                "Skipping mknod for {} ({}:{}): {}; waiting for device manager",
                path.display(),
                major,
                minor,
                err
            );
            return Ok(None);
        }
        return Err(AppError::Internal(format!(
            "Failed to create HID device node {} ({}:{}): {}",
            path.display(),
            major,
            minor,
            err
        )));
    }

    let meta = std::fs::symlink_metadata(path).map_err(|e| {
        AppError::Internal(format!(
            "Failed to inspect HID device node {}: {}",
            path.display(),
            e
        ))
    })?;
    if !meta.file_type().is_char_device() || meta.rdev() != expected_rdev {
        return Err(AppError::Internal(format!(
            "HID device node {} changed during creation",
            path.display()
        )));
    }
    debug!(
        "Created HID device node {} ({}:{})",
        path.display(),
        major,
        minor
    );
    Ok(Some(CreatedHidNode {
        path: path.to_path_buf(),
        device: meta.dev(),
        inode: meta.ino(),
        rdev: expected_rdev,
    }))
}

#[cfg(not(target_os = "linux"))]
pub(super) fn ensure_hid_device_node(
    _path: &Path,
    _major: u32,
    _minor: u32,
) -> Result<Option<CreatedHidNode>> {
    Ok(None)
}

impl CreatedHidNode {
    pub(super) fn remove(self) {
        #[cfg(unix)]
        {
            use std::os::unix::fs::{FileTypeExt, MetadataExt};
            if let Ok(meta) = std::fs::symlink_metadata(&self.path) {
                if meta.file_type().is_char_device()
                    && meta.dev() == self.device
                    && meta.ino() == self.inode
                    && meta.rdev() == self.rdev
                {
                    let _ = std::fs::remove_file(&self.path);
                }
            }
        }
    }
}

impl GadgetFunction for HidFunction {
    fn name(&self) -> &str {
        &self.name
    }

    fn create(&self, gadget_path: &Path) -> Result<()> {
        let func_path = self.function_path(gadget_path);
        create_dir(&func_path)?;

        write_file(
            &func_path.join("protocol"),
            &self.func_type.protocol().to_string(),
        )?;
        write_file(
            &func_path.join("subclass"),
            &self.func_type.subclass().to_string(),
        )?;
        write_file(
            &func_path.join("report_length"),
            &self.func_type.report_length(self.keyboard_leds).to_string(),
        )?;

        write_bytes(
            &func_path.join("report_desc"),
            self.func_type.report_desc(self.keyboard_leds),
        )?;

        // Supported by the PiKVM HID kernel patch. Older kernels simply do
        // not expose this ConfigFS attribute.
        let _ = write_file_if_exists(&func_path.join("wakeup_on_write"), "1")?;

        debug!(
            "Created HID function: {} at {}",
            self.name(),
            func_path.display()
        );
        Ok(())
    }

    fn link(&self, config_path: &Path, gadget_path: &Path) -> Result<()> {
        let func_path = self.function_path(gadget_path);
        let link_path = config_path.join(self.name());

        if !link_path.exists() {
            create_symlink(&func_path, &link_path)?;
            debug!("Linked HID function {} to config", self.name());
        }

        Ok(())
    }

    fn unlink(&self, config_path: &Path) -> Result<()> {
        let link_path = config_path.join(self.name());
        remove_file(&link_path)?;
        debug!("Unlinked HID function {}", self.name());
        Ok(())
    }

    fn cleanup(&self, gadget_path: &Path) -> Result<()> {
        let func_path = self.function_path(gadget_path);
        remove_dir(&func_path)?;
        debug!("Cleaned up HID function {}", self.name());
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_hid_function_types() {
        assert_eq!(HidFunctionType::Keyboard.report_length(false), 8);
        assert_eq!(HidFunctionType::Keyboard.report_length(true), 8);
        assert_eq!(HidFunctionType::MouseRelative.report_length(false), 4);
        assert_eq!(HidFunctionType::MouseAbsolute.report_length(false), 6);
    }

    #[test]
    fn test_hid_function_names() {
        let kb = HidFunction::keyboard(0, false);
        assert_eq!(kb.name(), "hid.usb0");
        assert_eq!(kb.device_path(), PathBuf::from("/dev/hidg0"));

        let mouse = HidFunction::mouse_relative(1);
        assert_eq!(mouse.name(), "hid.usb1");
    }
}
