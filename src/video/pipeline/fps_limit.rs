use std::sync::OnceLock;
use std::time::{Duration, Instant};

use crate::error::{AppError, Result};

const H264_MAX_FPS_ENV: &str = "ONE_KVM_H264_MAX_FPS";
// Tolerate small scheduling jitter around a frame boundary without building a queue.
const FRAME_BOUNDARY_TOLERANCE: Duration = Duration::from_millis(1);

pub(super) fn h264_fps_limit_from_env() -> Result<Option<u32>> {
    static LIMIT: OnceLock<std::result::Result<Option<u32>, String>> = OnceLock::new();
    LIMIT
        .get_or_init(|| match std::env::var(H264_MAX_FPS_ENV) {
            Ok(value) => parse_fps_limit(&value).map(Some),
            Err(std::env::VarError::NotPresent) => Ok(None),
            Err(error) => Err(format!("{H264_MAX_FPS_ENV}: {error}")),
        })
        .clone()
        .map_err(AppError::Config)
}

fn parse_fps_limit(value: &str) -> std::result::Result<u32, String> {
    let fps = value.parse::<u32>().unwrap_or(0);
    if !(1..=crate::video::MAX_VIDEO_FPS).contains(&fps) {
        return Err(format!(
            "{H264_MAX_FPS_ENV} must be a frame rate between 1 and {}",
            crate::video::MAX_VIDEO_FPS
        ));
    }
    Ok(fps)
}

/// Limit the average encode rate without waiting on, or queuing, old frames.
pub(super) struct FrameRateLimiter {
    interval: Option<Duration>,
    next_frame: Option<Instant>,
}

impl FrameRateLimiter {
    pub(super) fn new(fps: Option<u32>) -> Self {
        Self::with_interval(fps, None)
    }

    /// Respect both the requested rate and the encoder's negotiated interval.
    pub(super) fn with_interval(fps: Option<u32>, negotiated: Option<Duration>) -> Self {
        let requested = fps.map(|fps| Duration::from_secs(1) / fps.max(1));
        let interval = match (requested, negotiated) {
            (Some(requested), Some(negotiated)) => Some(requested.max(negotiated)),
            (requested, negotiated) => requested.or(negotiated),
        };
        Self {
            interval,
            next_frame: None,
        }
    }

    pub(super) fn interval(&self) -> Option<Duration> {
        self.interval
    }

    pub(super) fn allow(&mut self, now: Instant) -> bool {
        let Some(interval) = self.interval else {
            return true;
        };
        let Some(next_frame) = self.next_frame else {
            self.next_frame = Some(now + interval);
            return true;
        };
        // Capture wakeups can vary slightly around a frame boundary.
        if now + FRAME_BOUNDARY_TOLERANCE < next_frame {
            return false;
        }
        let next = next_frame + interval;
        // Do not accumulate a backlog after capture or encoding stalls.
        self.next_frame = Some(if now >= next { now + interval } else { next });
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_limit_boundaries() {
        assert!(parse_fps_limit("0").is_err());
        assert_eq!(parse_fps_limit("1").unwrap(), 1);
        assert_eq!(parse_fps_limit("120").unwrap(), 120);
        assert!(parse_fps_limit("121").is_err());
        assert!(parse_fps_limit("bad").is_err());
    }

    #[test]
    fn frame_boundary_includes_the_scheduling_tolerance() {
        let start = Instant::now();
        let mut limiter = FrameRateLimiter::new(Some(10));
        assert!(limiter.allow(start));
        assert!(!limiter.allow(start + Duration::from_millis(98)));
        assert!(limiter.allow(start + Duration::from_millis(99)));
    }

    #[test]
    fn negotiated_interval_limits_the_rate() {
        let interval = Duration::from_nanos(33_366_667);
        let limiter = FrameRateLimiter::with_interval(Some(60), Some(interval));
        assert_eq!(limiter.interval(), Some(interval));
        let slower = FrameRateLimiter::with_interval(Some(24), Some(interval));
        assert_eq!(slower.interval(), Some(Duration::from_secs(1) / 24));
    }

    #[test]
    fn limits_input_without_burst_after_a_stall() {
        let start = Instant::now();
        let mut limiter = FrameRateLimiter::new(Some(30));
        assert!(limiter.allow(start));
        assert!(!limiter.allow(start + Duration::from_millis(16)));
        assert!(limiter.allow(start + Duration::from_millis(34)));
        assert!(limiter.allow(start + Duration::from_secs(1)));
        assert!(!limiter.allow(start + Duration::from_millis(1001)));
        assert!(limiter.allow(start + Duration::from_millis(1034)));
    }

    #[test]
    fn unset_limit_does_not_drop_frames() {
        let now = Instant::now();
        let mut limiter = FrameRateLimiter::new(None);
        assert!(limiter.allow(now));
        assert!(limiter.allow(now));
    }
}
