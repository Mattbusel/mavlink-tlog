//! The .tlog container: an 8 byte big-endian timestamp (microseconds since
//! the Unix epoch) before every MAVLink frame, as written by QGroundControl,
//! Mission Planner and MAVProxy.

use crate::frame::{CrcPolicy, FrameError, FrameRef};

/// Length of the timestamp before every frame.
pub const TIMESTAMP_LEN: usize = 8;

/// One record: a frame and the time the logger received it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Record<'a> {
    /// Microseconds since the Unix epoch, as written by the logger.
    pub timestamp_us: u64,
    /// The MAVLink frame.
    pub frame: FrameRef<'a>,
}

/// Options for reading.
#[derive(Debug, Clone, Copy)]
pub struct ReadOptions {
    /// Checksum policy for frames.
    pub crc: CrcPolicy,
    /// When a frame's checksum cannot be verified (unknown id under
    /// [`CrcPolicy::Lenient`], or [`CrcPolicy::Off`]), its timestamp must be
    /// within this many microseconds of the previous record, or it is taken
    /// for a false start while resynchronizing. Default: one day.
    pub unverified_window_us: u64,
}

impl Default for ReadOptions {
    fn default() -> Self {
        ReadOptions {
            crc: CrcPolicy::Lenient,
            unverified_window_us: 86_400_000_000,
        }
    }
}

/// What the reader had to skip.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ReadStats {
    /// Records returned.
    pub records: u64,
    /// Bytes skipped while looking for the next valid record.
    pub skipped_bytes: u64,
    /// Places where a frame structure was found but its checksum was wrong.
    pub bad_crc: u64,
    /// Places where a frame named a message id not in the table (strict policy).
    pub unknown_messages: u64,
    /// Bytes at the end of the input that did not form a complete record.
    pub truncated_tail: u64,
}

pub(crate) enum Attempt<'a> {
    Ok(Record<'a>, usize),
    Incomplete,
    Invalid(Option<FrameError>),
}

pub(crate) fn try_record<'a>(
    buf: &'a [u8],
    opts: &ReadOptions,
    prev_ts: Option<u64>,
) -> Attempt<'a> {
    if buf.len() < TIMESTAMP_LEN + 1 {
        return Attempt::Incomplete;
    }
    let ts = u64::from_be_bytes(buf[..TIMESTAMP_LEN].try_into().expect("8 bytes"));
    let frame = match FrameRef::parse_unchecked(&buf[TIMESTAMP_LEN..]) {
        Ok(f) => f,
        Err(FrameError::Incomplete { .. }) => return Attempt::Incomplete,
        Err(e) => return Attempt::Invalid(Some(e)),
    };
    let verified = match opts.crc {
        CrcPolicy::Off => false,
        CrcPolicy::Lenient => crate::frame::message_info(frame.msg_id()).is_some(),
        CrcPolicy::Strict | CrcPolicy::Custom(_) => true,
    };
    if let Err(e) = frame.check(opts.crc) {
        return Attempt::Invalid(Some(e));
    }
    if !verified {
        if let Some(p) = prev_ts {
            if ts.abs_diff(p) > opts.unverified_window_us {
                return Attempt::Invalid(None);
            }
        }
    }
    Attempt::Ok(
        Record {
            timestamp_us: ts,
            frame,
        },
        TIMESTAMP_LEN + frame.len(),
    )
}

/// Ends the input. `cut` holds the stats from the first incomplete frame
/// since the last record: when it is set, every byte from that frame on is a
/// truncated tail, not damage.
pub(crate) fn end_input(stats: &mut ReadStats, cut: &mut Option<ReadStats>, rest: u64) {
    if let Some(at_cut) = cut.take() {
        let tail = stats.skipped_bytes - at_cut.skipped_bytes + rest;
        *stats = at_cut;
        stats.truncated_tail += tail;
    } else {
        stats.truncated_tail += rest;
    }
}

pub(crate) fn note_invalid(stats: &mut ReadStats, e: Option<FrameError>) {
    match e {
        Some(FrameError::BadCrc { .. }) | Some(FrameError::PayloadTooLong { .. }) => {
            stats.bad_crc += 1
        }
        Some(FrameError::UnknownMessage(_)) => stats.unknown_messages += 1,
        _ => {}
    }
}

/// Reads records from a tlog held in memory, without allocating.
///
/// On a damaged record it skips forward one byte at a time until a valid
/// record starts, and counts what it skipped in [`TlogSlice::stats`].
///
/// ```
/// use mavlink_tlog::TlogSlice;
///
/// let bytes = std::fs::read("tests/data/rust-mavlink-log.tlog").unwrap();
/// let mut log = TlogSlice::new(&bytes);
/// let heartbeats = log.by_ref().filter(|r| r.frame.msg_id() == 0).count();
/// assert!(heartbeats > 0);
/// assert_eq!(log.stats().skipped_bytes, 0);
/// ```
#[derive(Debug, Clone)]
pub struct TlogSlice<'a> {
    buf: &'a [u8],
    pos: usize,
    opts: ReadOptions,
    prev_ts: Option<u64>,
    stats: ReadStats,
    /// Stats at the first incomplete frame since the last record.
    cut: Option<ReadStats>,
    /// End of the chain of frames that [`TlogSlice::next_checked`] found to
    /// line up; 0 when there is none.
    chain_end: usize,
}

impl<'a> TlogSlice<'a> {
    /// A reader with default options.
    pub fn new(buf: &'a [u8]) -> Self {
        Self::with_options(buf, ReadOptions::default())
    }

    /// A reader with the given options.
    pub fn with_options(buf: &'a [u8], opts: ReadOptions) -> Self {
        TlogSlice {
            buf,
            pos: 0,
            opts,
            prev_ts: None,
            stats: ReadStats::default(),
            cut: None,
            chain_end: 0,
        }
    }

    /// What has been skipped so far.
    pub fn stats(&self) -> ReadStats {
        self.stats
    }

    /// Byte offset of the next unread record.
    pub fn position(&self) -> usize {
        self.pos
    }
}

impl<'a> TlogSlice<'a> {
    /// The next record, like [`Iterator::next`], with one difference: a
    /// frame that fails its checksum ([`FrameError::BadCrc`]) or is longer
    /// than its message allows ([`FrameError::PayloadTooLong`]) is returned
    /// with that error when its boundaries line up, instead of being
    /// skipped. They line up when the frames from it on follow one another
    /// to a record that passes its checks, to the end of the input, or to a
    /// final frame the end of the input cuts short. Such a frame is often a
    /// message defined differently from the built-in table (another
    /// dialect, an older or newer definition), not damage.
    ///
    /// Frames returned with an error are counted in [`ReadStats::records`]
    /// and [`ReadStats::bad_crc`]. When the boundaries do not line up, the
    /// reader resynchronizes as [`Iterator::next`] does.
    pub fn next_checked(&mut self) -> Option<(Record<'a>, Option<FrameError>)> {
        self.step(true)
    }

    fn step(&mut self, keep_bad: bool) -> Option<(Record<'a>, Option<FrameError>)> {
        loop {
            match try_record(&self.buf[self.pos..], &self.opts, self.prev_ts) {
                Attempt::Ok(rec, used) => {
                    self.pos += used;
                    self.cut = None;
                    self.prev_ts = Some(rec.timestamp_us);
                    self.stats.records += 1;
                    return Some((rec, None));
                }
                Attempt::Incomplete => {
                    let rest = (self.buf.len() - self.pos) as u64;
                    // A damaged length byte can make a record look longer
                    // than the input: keep scanning past it, and count it as
                    // a truncated tail if no record follows.
                    if rest > (TIMESTAMP_LEN + 1) as u64 {
                        self.cut.get_or_insert(self.stats);
                        self.skip();
                        continue;
                    }
                    end_input(&mut self.stats, &mut self.cut, rest);
                    self.pos = self.buf.len();
                    return None;
                }
                Attempt::Invalid(e) => {
                    note_invalid(&mut self.stats, e);
                    if let Some(
                        e @ (FrameError::BadCrc { .. } | FrameError::PayloadTooLong { .. }),
                    ) = e
                    {
                        if keep_bad {
                            if let Some(rec) = self.lined_up() {
                                self.pos += TIMESTAMP_LEN + rec.frame.len();
                                self.cut = None;
                                self.prev_ts = Some(rec.timestamp_us);
                                self.stats.records += 1;
                                return Some((rec, Some(e)));
                            }
                        }
                    }
                    self.skip();
                }
            }
        }
    }

    fn skip(&mut self) {
        self.pos += 1;
        self.stats.skipped_bytes += 1;
        // The position is now inside a frame of the chain, if any.
        self.chain_end = 0;
    }

    /// The frame at the current position, if the frames from it on follow
    /// one another to a record that passes its checks, to the end of the
    /// input or to a final frame the end of the input cuts short, and its
    /// timestamp is within the window of the previous record.
    fn lined_up(&mut self) -> Option<Record<'a>> {
        let buf = self.buf;
        let at = |p: usize| FrameRef::parse_unchecked(buf.get(p + TIMESTAMP_LEN..)?).ok();
        let frame = at(self.pos)?;
        let ts = u64::from_be_bytes(buf[self.pos..self.pos + TIMESTAMP_LEN].try_into().ok()?);
        if let Some(p) = self.prev_ts {
            if ts.abs_diff(p) > self.opts.unverified_window_us {
                return None;
            }
        }
        if self.pos >= self.chain_end {
            let mut p = self.pos + TIMESTAMP_LEN + frame.len();
            loop {
                match try_record(&buf[p..], &self.opts, None) {
                    Attempt::Ok(..) | Attempt::Incomplete => break,
                    Attempt::Invalid(_) => p += TIMESTAMP_LEN + at(p)?.len(),
                }
            }
            self.chain_end = p;
        }
        Some(Record {
            timestamp_us: ts,
            frame,
        })
    }
}

impl<'a> Iterator for TlogSlice<'a> {
    type Item = Record<'a>;

    fn next(&mut self) -> Option<Record<'a>> {
        self.step(false).map(|(rec, _)| rec)
    }
}
