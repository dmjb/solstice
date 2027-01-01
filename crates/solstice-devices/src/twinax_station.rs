//! A twinax display station at the cable: the regeneration buffer, the three registers, the
//! indicators, the keystroke buffer and the command queue, driven by 16-bit frames.
//!
//! [`Display5250`](crate::display5250::Display5250) is a station one level up: it is painted by
//! the 5250 datastream and does its own field editing.  A [`TwinaxStation`] knows no
//! datastream and no fields.  It is what the workstation controller drives: the controller polls
//! it, reads its keystrokes, and writes and moves bytes in its buffer by command; every keystroke
//! is the controller's to interpret.  Above this type sits the controller's code; below it, only
//! the user's keyboard and the screen the buffer paints.
//!
//! The interface is the one IBM's attachment information for the 5250 family (1989, chapter 2
//! for the 5251 model 11, chapters 12-13 for the 3180-2 and the 3196) describes.  The section
//! numbers below are that book's.
//!
//! ## The frame
//!
//! A [`Frame`] is 16 bits, bit 0 the most significant: bits 0-2 fill (zero), bit 3 even parity
//! over bits 3-15, bits 4-6 the station address (`111` = end of message), bits 7-14 the command
//! or data byte, bit 15 the stop bit (one).  A command byte is either the **basic format**,
//! device 3 bits + command 5 bits (`000` base, `001` keyboard, `010` indicators), or the
//! **feature format**, device 4 bits + command 4 bits (`1000` model, `1001` magnetic stripe
//! reader, `1010` light pen).  [`Command::decode`] names them.
//!
//! ## A message
//!
//! [`TwinaxStation::receive`] takes one controller message: the frames between a line turnaround
//! and the end-of-message address.  The first frame's station address selects the station; a
//! message to another address is ignored (a parity error in it is not: every station on the
//! cable sees it).  The answer is the station's frames for that message: the poll response, or
//! the data an Activate Read releases, the last one with the end-of-message address.
//!
//! ## What this type decides
//!
//! * **Commands run when they arrive.**  A real station queues up to 16 frames and works them
//!   off FIFO, reporting busy meanwhile; here a queue load is carried out as it is received, so the
//!   next poll already sees it done.  The protocol rules the queue implies are kept: 16 frames at
//!   most (input queue overrun), after End of Queue nothing but Poll until a poll answers not
//!   busy, a preactivate command last, and busy after an Activate (answered to one poll, then done).
//! * **A new response level is ready at once, and only for a new response.**  The station may
//!   take up to 225 ms after a poll with ACK to make a new level available (2.4.3.1.6); here it is
//!   ready at the next poll.  The level changes only when the station has a new response (a
//!   keystroke) to present; an ACK with none takes the old response and keeps the level.
//! * **No timing, no diagnostics.**  Base Reset is instant (the station is off line for seconds
//!   on the cable); the automatic reset after 2 s of silence and the inter-frame fill are not
//!   modelled; the fill count Set Mode carries is kept and reported only.  The System Available
//!   light is timed by whoever draws the station, from the count of messages addressed to it
//!   ([`TwinaxStation::addressed`]).

use std::collections::VecDeque;

use crate::stations::{StationModel, STATIONS};

/// One 16-bit cable frame (the module note): bits 4-6 the station address, bits 7-14 a byte.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Frame(pub u16);

/// The station address that ends a message (`111`).
pub const END_OF_MESSAGE: u8 = 7;

impl Frame {
    /// A frame to or from `station` (0-6, or [`END_OF_MESSAGE`]) carrying `byte`, its parity set.
    pub fn new(station: u8, byte: u8) -> Frame {
        let body = (u16::from(station & 7) << 9) | (u16::from(byte) << 1) | 1;
        let parity = if body.count_ones() % 2 == 1 { 1 << 12 } else { 0 };
        Frame(body | parity)
    }

    /// The last frame of a message: [`END_OF_MESSAGE`] carrying `byte`.
    pub fn last(byte: u8) -> Frame {
        Frame::new(END_OF_MESSAGE, byte)
    }

    /// Bits 4-6.
    pub fn station(self) -> u8 {
        ((self.0 >> 9) & 7) as u8
    }

    /// Bits 7-14.
    pub fn byte(self) -> u8 {
        ((self.0 >> 1) & 0xFF) as u8
    }

    /// Even parity over bits 3-15, the fill bits zero and the stop bit one.
    pub fn sound(self) -> bool {
        self.0 & 0xE000 == 0 && self.0 & 1 == 1 && (self.0 & 0x1FFF).count_ones() % 2 == 0
    }
}

impl std::fmt::Debug for Frame {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Frame({}:{:02X})", self.station(), self.byte())
    }
}

/// A device a command addresses (2.2.3.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Device {
    Base,
    Keyboard,
    Indicators,
    /// A basic-format address no station of the catalog has (`011`-`111`).
    Other(u8),
    /// Feature format `1000`.
    Model,
    /// Feature format `1001`.
    StripeReader,
    /// Feature format `1010`.
    LightPen,
}

/// A command byte, named (2.3, Figure 18; 12.4.6 for the shadow cursor, 12.4.7 for Search General).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// `xxx10000` with bit 7 zero; bit 8 resets a line parity error, bit 9 is ACK.
    Poll { reset_parity: bool, ack: bool },
    ActivateRead,
    ActivateWrite,
    /// `01100010`.
    EndOfQueue,
    /// `00001111` (3180-2 family), one parameter frame.
    LoadShadowCursor,
    Clear(Device),
    Exchange(Device),
    InsertCharacter(Device),
    LoadAddressCounter(Device),
    LoadCursor(Device),
    LoadReference(Device),
    MoveData(Device),
    ReadData(Device),
    ReadDeviceId(Device),
    ReadImmediateField(Device),
    ReadBetweenLimits(Device),
    ReadToEndOfLine(Device),
    ReadToEndOfField(Device),
    ReadRegisters(Device),
    Reset(Device),
    /// `00001101` (3180-2 family), three parameter frames.
    SearchGeneral(Device),
    SearchNextAttribute(Device),
    SearchNextNull(Device),
    SetMode(Device),
    WriteControlData(Device),
    WriteDataLoadCursor(Device),
    WriteData(Device),
    WriteImmediateData(Device),
    /// A pattern Figure 18 does not define.
    Undefined(u8),
}

impl Command {
    /// The command a command frame's byte names.
    pub fn decode(b: u8) -> Command {
        match b {
            0x62 => return Command::EndOfQueue,
            0x0F => return Command::LoadShadowCursor,
            _ => {}
        }
        if b & 0x9F == 0x10 {
            return Command::Poll { reset_parity: b & 0x40 != 0, ack: b & 0x20 != 0 };
        }
        if (0x80..0xB0).contains(&b) {
            let dev = match b >> 4 {
                8 => Device::Model,
                9 => Device::StripeReader,
                _ => Device::LightPen,
            };
            return match b & 0x0F {
                0x8 => Command::ReadData(dev),
                0xC => Command::ReadDeviceId(dev),
                0x2 => Command::Reset(dev),
                _ => Command::Undefined(b),
            };
        }
        let dev = match b >> 5 {
            0 => Device::Base,
            1 => Device::Keyboard,
            2 => Device::Indicators,
            d => Device::Other(d),
        };
        match b & 0x1F {
            0x00 => Command::ActivateRead,
            0x01 => Command::ActivateWrite,
            0x02 => Command::Reset(dev),
            0x03 => Command::InsertCharacter(dev),
            0x04 => Command::SearchNextAttribute(dev),
            0x05 => Command::WriteControlData(dev),
            0x06 => Command::MoveData(dev),
            0x07 => Command::LoadReference(dev),
            0x08 => Command::ReadData(dev),
            0x0A => Command::ReadToEndOfLine(dev),
            0x0C => Command::ReadDeviceId(dev),
            0x0D => Command::SearchGeneral(dev),
            0x11 => Command::WriteDataLoadCursor(dev),
            0x12 => Command::Clear(dev),
            0x13 => Command::SetMode(dev),
            0x14 => Command::SearchNextNull(dev),
            0x15 => Command::LoadAddressCounter(dev),
            0x16 => Command::Exchange(dev),
            0x17 => Command::LoadCursor(dev),
            0x18 => Command::ReadToEndOfField(dev),
            0x19 => Command::ReadImmediateField(dev),
            0x1A => Command::ReadBetweenLimits(dev),
            0x1C => Command::ReadRegisters(dev),
            0x1D => Command::WriteImmediateData(dev),
            0x1E => Command::WriteData(dev),
            _ => Command::Undefined(b),
        }
    }
}

/// Exception status, poll response bits 11-13 (2.4.3.1.5, Figure 24).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Exception {
    /// `001`; the 3180-2 family calls it the operation exception (12.1).
    NullOrAttribute = 1,
    InvalidActivate = 2,
    InvalidCommand = 4,
    Overrun = 5,
    InvalidRegister = 6,
    PowerOn = 7,
}

/// Which diagnostic logout Read Registers to the indicators returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Logout {
    /// Six frames (2.4.5.1).
    Short,
    /// 29 frames: the first five as the short form, the machine type (4) and model (2) in
    /// EBCDIC, 18 frames of ROS EC numbers (12.4.2).
    Long,
}

/// One twinax display station, as the cable sees it.  Its 5250 identity (device type and model)
/// is its [`StationModel`] row; what the cable adds is here.
#[derive(Debug, PartialEq, Eq)]
pub struct TwinaxModel {
    pub station: &'static StationModel,
    /// The Read Device ID answer from the model feature address (2.4.8.2, Figure 39).
    pub model_id: u8,
    /// The Read Device ID answer from the keyboard (2.4.8.3, Figure 41).
    pub keyboard_id: u8,
    /// The screen sizes (rows, columns), the first the one at power on; a second is the one
    /// Write Control Data's second frame selects (12.4.4.2 bit 11).
    pub sizes: &'static [(usize, usize)],
    /// User-accessible buffer positions.
    pub storage: usize,
    /// The 3180-2 family's additions: the second Write Control Data frame, Load Shadow Cursor
    /// Register, Read Data to the base, Search General (12.1).
    pub extended: bool,
    pub logout: Logout,
    /// Frame 2 of the 3180-2 family's Read Data to the model ID (12.4.3.2): style data.  Frames
    /// 3-16 are zero here (the book refers them to a page the scan does not carry).
    pub style: u8,
    /// The 5292 family's (chapter 8): the field attributes are seven colors (Figure 101), and
    /// Write Control Data's bit 11 (reverse screen) is unused (8.6).  8.7's rule -- a poll with
    /// both bits 8 and 9 answers the former response -- is not kept: the 2661's code acknowledges
    /// every station with that poll (`70`), so a station that kept the rule would never take an
    /// acknowledgement and the controller would read the same keystroke forever.
    pub colors: bool,
}

impl TwinaxModel {
    pub fn name(&self) -> String {
        self.station.name()
    }
}

/// The twinax stations.  The 5251-11 is chapter 2 itself; the 3180-2 adds the 27 x 132 screen and
/// a message line; the 3196 is the 3180-2 without either (13.0); the 3179-2 answers as the 5292
/// model 1 (chapter 8: seven colors) with the Enhanced Keyboard (8.11), and takes the 3180-2
/// family's commands as the 2661's code expects of it.
pub static TWINAX_STATIONS: [TwinaxModel; 4] = [
    TwinaxModel {
        station: &STATIONS[4],
        model_id: 0x10,
        keyboard_id: 0x82,
        sizes: &[(24, 80)],
        // 2000, as the 5251-11's: the controller clears a 3196's buffer through 0x7CF
        storage: 2000,
        extended: true,
        logout: Logout::Long,
        style: 0xFF,
        colors: false,
    },
    TwinaxModel {
        station: &STATIONS[2],
        model_id: 0x20,
        keyboard_id: 0x02,
        sizes: &[(24, 80), (27, 132)],
        storage: 27 * 132 + 132,
        extended: true,
        logout: Logout::Long,
        style: 0xFE,
        colors: false,
    },
    TwinaxModel {
        station: &STATIONS[7],
        model_id: 0x00,
        keyboard_id: 0x02,
        sizes: &[(24, 80)],
        storage: 2000,
        extended: false,
        logout: Logout::Short,
        style: 0,
        colors: false,
    },
    TwinaxModel {
        station: &STATIONS[3],
        // 2.4.8.2, Figure 39: 5292 model 1 or 3179 model 2
        model_id: 0x40,
        // Figure 41: the Enhanced Keyboard (3179-2, 3196 and 3197 only)
        keyboard_id: 0x82,
        sizes: &[(24, 80)],
        // beyond the screen: the 2661's code sets the address counter to 0x800 and the reference
        // to 0x813 on a display that answers 0x40 (measured), so it holds at least that much
        storage: 0x814,
        // the 3180-2 family's commands, beyond chapter 8's 5292: the 2661's code sends Read Data
        // to the model ID to a display that answers 0x40 and repeats it while the display
        // refuses it, so the 3179-2 it was written for took it
        extended: true,
        logout: Logout::Short,
        style: 0,
        colors: true,
    },
];

/// The twinax row for `devtype` and `model` (either spelling of the model).
pub fn lookup(devtype: &str, model: &str) -> Option<&'static TwinaxModel> {
    let s = crate::stations::lookup(devtype, model)?;
    TWINAX_STATIONS.iter().find(|t| std::ptr::eq(t.station, s))
}

/// The Base ID word (2.4.8.1, Figure 38): `11` (every display but the 5251-1 and 5252-1), `00`
/// display, `0010`.
const BASE_ID: u8 = 0xC2;

/// Indicator bits, the Write Data and Load Cursor data word to the indicators (2.4.16.1).
pub mod indicator {
    pub const MESSAGE_WAITING: u8 = 0x80;
    pub const SHIFT: u8 = 0x20;
    pub const KATAKANA: u8 = 0x10;
    pub const INSERT: u8 = 0x08;
    pub const DIACRITIC: u8 = 0x04;
    pub const INPUT_INHIBITED: u8 = 0x02;
}

/// What Write Control Data last set (2.4.4, 12.4.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Control {
    pub cursor_hidden: bool,
    pub cursor_blink: bool,
    pub reverse_screen: bool,
    pub clicker_off: bool,
    /// Times the alarm was asked to sound.
    pub alarms: u32,
    pub message_line: bool,
}

/// A preactivate command waiting for its Activate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Waiting {
    /// Data frames ready for an Activate Read.
    Read(Read),
    /// Data an Activate Write stores, from this address; `advance` moves the address counter.
    Write { at: u16, advance: bool },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Read {
    DeviceId(u8),
    /// Read Data to the model ID feature (12.4.3.2): 16 frames of extended identification.
    ModelData,
    Registers,
    Logout,
    /// `from..=to`, the address counter left at `to + 1` when `advance`.
    Span { from: u16, to: u16, advance: bool },
}

/// Counters the indicators' diagnostic logout reports (2.4.5.1).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Logbook {
    parity_errors: u8,
    exceptions: u8,
    last_exception: u8,
    before_exception: u8,
    last_command: u8,
}

/// A twinax display station (the module note).
#[derive(Debug, Clone)]
pub struct TwinaxStation {
    pub model: &'static TwinaxModel,
    /// The station address on the cable, 0-6.
    pub address: u8,
    regen: Vec<u8>,
    address_counter: u16,
    reference: u16,
    cursor: u16,
    shadow_row: Option<u8>,
    wide: bool,
    control: Control,
    indicators: u8,
    keys: VecDeque<u8>,
    overrun: bool,
    level: bool,
    key_response: u8,
    two_frames: bool,
    fill: u8,
    exception: Option<Exception>,
    line_parity: bool,
    busy: bool,
    after_eoq: bool,
    waiting: Option<Waiting>,
    /// Messages addressed to this station so far: what its System Available light follows.
    addressed: u64,
    log: Logbook,
}

/// Keystrokes the station holds for the controller (2.4.1, "up to 4").
pub const KEY_BUFFER: usize = 4;
/// Frames one queue load may hold (2.7).
const QUEUE: usize = 16;

impl TwinaxStation {
    /// A station of `model` at cable `address`, just powered on.
    pub fn new(model: &'static TwinaxModel, address: u8) -> TwinaxStation {
        let mut s = TwinaxStation {
            model,
            address: address.min(6),
            regen: vec![0; model.storage],
            address_counter: 0,
            reference: 0,
            cursor: 0,
            shadow_row: None,
            wide: false,
            control: Control::default(),
            indicators: 0,
            keys: VecDeque::new(),
            overrun: false,
            level: false,
            key_response: 0,
            two_frames: false,
            fill: 0,
            exception: None,
            line_parity: false,
            busy: false,
            after_eoq: false,
            waiting: None,
            addressed: 0,
            log: Logbook::default(),
        };
        s.reset();
        s
    }

    /// How many messages addressed to this station it has taken, poll or command.  The System
    /// Available light is the station's own: on while such messages keep arriving, at least one
    /// in every 200 ms (2.4, after Figure 53).  Whoever draws the station times the count.
    pub fn addressed(&self) -> u64 {
        self.addressed
    }

    /// The buffer, every user-accessible position.
    pub fn regen(&self) -> &[u8] {
        &self.regen
    }

    /// The screen size in force: (rows, columns).
    pub fn size(&self) -> (usize, usize) {
        if self.wide {
            self.model.sizes[self.model.sizes.len() - 1]
        } else {
            self.model.sizes[0]
        }
    }

    /// The registers: (address counter, cursor, reference counter).
    pub fn registers(&self) -> (u16, u16, u16) {
        (self.address_counter, self.cursor, self.reference)
    }

    pub fn indicators(&self) -> u8 {
        self.indicators
    }

    pub fn control(&self) -> Control {
        self.control
    }

    pub fn exception(&self) -> Option<Exception> {
        self.exception
    }

    pub fn shadow_row(&self) -> Option<u8> {
        self.shadow_row
    }

    /// Keystrokes held for the controller, not yet polled (at most four).
    pub fn keys_waiting(&self) -> usize {
        self.keys.len()
    }

    /// The user presses (or, with bit 0x80, releases) the key of `scan` (enhanced keyboard
    /// scan code).  A fifth keystroke not yet polled is lost, and the poll reports the overrun
    /// with scan code `FF` (2.4.3.2).
    pub fn key(&mut self, scan: u8) {
        if self.keys.len() < KEY_BUFFER && !self.overrun {
            self.keys.push_back(scan);
        } else {
            self.overrun = true;
            self.control.clicker_off = true;
        }
    }

    /// One controller message (the module note); the station's frames in answer.
    pub fn receive(&mut self, message: &[Frame]) -> Vec<Frame> {
        let Some(first) = message.first() else { return Vec::new() };
        if !first.sound() {
            // every station sees a bad first frame (2.4.3.1.2)
            self.parity_error();
            return Vec::new();
        }
        if first.station() != self.address {
            return Vec::new();
        }
        if message.iter().any(|f| !f.sound()) {
            self.parity_error();
            return Vec::new();
        }
        self.addressed += 1;
        let command = Command::decode(first.byte());
        if let Command::Poll { reset_parity, ack } = command {
            return self.poll(reset_parity, ack);
        }
        if self.line_parity || self.after_eoq {
            return Vec::new();
        }
        match command {
            Command::ActivateRead | Command::ActivateWrite => self.activate(command, &message[1..]),
            _ => {
                self.queue_load(message);
                Vec::new()
            }
        }
    }

    fn parity_error(&mut self) {
        self.line_parity = true;
        self.log.parity_errors = self.log.parity_errors.wrapping_add(1);
    }

    /// Base Reset, and power on (2.4.12).
    fn reset(&mut self) {
        self.regen.iter_mut().for_each(|b| *b = 0);
        self.address_counter = 0;
        self.reference = 0;
        self.cursor = 0;
        self.shadow_row = None;
        self.wide = false;
        self.control = Control::default();
        self.indicators = 0;
        self.keys.clear();
        self.overrun = false;
        self.level = false;
        self.key_response = 0;
        self.two_frames = false;
        self.exception = Some(Exception::PowerOn);
        self.busy = false;
        self.after_eoq = false;
        self.waiting = None;
    }

    /// The poll response (2.4.3): base status, then (after Set Mode) the keyboard frame.
    fn poll(&mut self, reset_parity: bool, ack: bool) -> Vec<Frame> {
        if reset_parity && self.line_parity && !self.busy {
            self.line_parity = false;
        }
        if ack && self.two_frames && !self.busy {
            // the ACK takes the response sent; a new level only when there is a new response to
            // present (a keystroke, or the overrun): a controller that polls with ACK while the
            // user types nothing sees one level, and a change of level means news.  (2.4.3.1.6
            // reads as a new level on every ACK; the controller's code and its line device's
            // watch on the poll expect this.)
            let next = match self.keys.pop_front() {
                Some(k) => Some(k),
                None if self.overrun => {
                    self.overrun = false;
                    Some(0xFF)
                }
                None => None,
            };
            match next {
                Some(k) => {
                    self.key_response = k;
                    self.level = !self.level;
                }
                None => self.key_response = 0,
            }
        }
        let status = (u8::from(self.busy) << 7)
            | (u8::from(self.line_parity) << 6)
            | (self.exception.map_or(0, |e| e as u8) << 1)
            | u8::from(self.level);
        if !self.busy {
            self.after_eoq = false;
        }
        // the work an Activate started is done by the next poll: busy is answered once
        // (inferred from the controller's code: it polls a station that answered busy after an
        // Activate Write until it is not, without sending a queue load, and fails the station
        // after five tries)
        self.busy = false;
        if self.two_frames {
            vec![Frame::new(self.address, status), Frame::last(self.key_response)]
        } else {
            vec![Frame::last(status)]
        }
    }

    /// An Activate (2.4.26): the waiting transfer, read out or written in.
    fn activate(&mut self, command: Command, data: &[Frame]) -> Vec<Frame> {
        let Some(waiting) = self.waiting.take() else {
            self.raise(Exception::InvalidActivate, command_byte(command));
            return Vec::new();
        };
        if self.exception.is_some() {
            return Vec::new();
        }
        self.busy = true;
        match (command, waiting) {
            (Command::ActivateRead, Waiting::Read(r)) => self.read_out(r),
            (Command::ActivateWrite, Waiting::Write { at, advance }) => {
                let mut a = usize::from(at);
                for f in data {
                    if a >= self.regen.len() {
                        self.raise(Exception::Overrun, 0x01);
                        break;
                    }
                    self.regen[a] = f.byte();
                    a += 1;
                }
                if advance {
                    self.address_counter = a as u16;
                }
                Vec::new()
            }
            _ => {
                self.raise(Exception::InvalidActivate, command_byte(command));
                Vec::new()
            }
        }
    }

    fn read_out(&mut self, r: Read) -> Vec<Frame> {
        let bytes: Vec<u8> = match r {
            Read::DeviceId(b) => vec![b],
            Read::ModelData => {
                let mut v = vec![0u8; 16];
                v[0] = self.model.model_id;
                v[1] = self.model.style;
                v
            }
            Read::Registers => [self.address_counter, self.cursor, self.reference]
                .iter()
                .flat_map(|v| v.to_be_bytes())
                .collect(),
            Read::Logout => self.logout(),
            Read::Span { from, to, advance } => {
                let v = self.regen[usize::from(from)..=usize::from(to)].to_vec();
                if advance {
                    self.address_counter = to.wrapping_add(1);
                }
                v
            }
        };
        let n = bytes.len();
        bytes
            .into_iter()
            .enumerate()
            .map(|(i, b)| if i + 1 == n { Frame::last(b) } else { Frame::new(self.address, b) })
            .collect()
    }

    fn logout(&self) -> Vec<u8> {
        let l = self.log;
        let mut v = vec![l.parity_errors, l.exceptions, l.last_exception << 1, l.before_exception, l.last_command];
        match self.model.logout {
            Logout::Short => v.push(0),
            Logout::Long => {
                v.extend(self.model.station.devtype.bytes().map(ebcdic_digit));
                v.extend(format!("{:0>2}", self.model.station.model).bytes().map(ebcdic_digit));
                v.extend([0x40; 18]);
            }
        }
        v
    }

    /// Note an exception (2.4.3.1.5): the rest of the queue load is dropped.
    fn raise(&mut self, e: Exception, command: u8) {
        if self.exception.is_none() || e == Exception::Overrun {
            self.exception = Some(e);
        }
        self.waiting = None;
        self.log.exceptions = self.log.exceptions.wrapping_add(1);
        self.log.last_exception = e as u8;
        self.log.before_exception = command;
    }

    /// A queue load: commands and their data frames, carried out in order (the module note).
    fn queue_load(&mut self, message: &[Frame]) {
        self.busy = false;
        if message.len() > QUEUE {
            self.raise(Exception::Overrun, message[0].byte());
            return;
        }
        let mut i = 0;
        while i < message.len() {
            let b = message[i].byte();
            let command = Command::decode(b);
            i += 1;
            if !matches!(command, Command::Poll { .. }) {
                self.log.last_command = b;
            }
            if self.waiting.is_some() && command != Command::EndOfQueue {
                self.raise(Exception::InvalidActivate, b);
                return;
            }
            if let Some(e) = self.exception {
                let allowed = match command {
                    Command::SetMode(Device::Base) | Command::Reset(Device::Base) => true,
                    Command::WriteControlData(Device::Base) => e != Exception::PowerOn,
                    _ => false,
                };
                if !allowed {
                    return;
                }
            }
            let need = operands(command, message.get(i).map(|f| f.byte()), self.model.extended);
            if i + need > message.len() {
                self.raise(Exception::InvalidCommand, b);
                return;
            }
            let data: Vec<u8> = message[i..i + need].iter().map(|f| f.byte()).collect();
            i += need;
            if let Err(e) = self.execute(command, &data) {
                self.raise(e, b);
                return;
            }
            if command == Command::EndOfQueue {
                self.after_eoq = true;
                return;
            }
        }
    }

    fn execute(&mut self, command: Command, data: &[u8]) -> Result<(), Exception> {
        use Command::*;
        let word = |d: &[u8]| u16::from_be_bytes([d[0], d[1]]);
        match command {
            EndOfQueue => {}
            LoadShadowCursor if self.model.extended => self.shadow_row = Some(data[0]),
            LoadAddressCounter(Device::Base) => self.address_counter = word(data),
            LoadReference(Device::Base) => self.reference = word(data),
            LoadCursor(Device::Base) => self.cursor = word(data),
            SetMode(Device::Base) => {
                self.fill = (data[0] >> 3).min(if self.model.extended { 31 } else { 30 });
                if self.exception == Some(Exception::PowerOn) {
                    self.exception = None;
                }
                self.two_frames = true;
                self.level = true;
                self.key_response = 0;
            }
            Reset(Device::Base) => self.reset(),
            Reset(Device::Model | Device::StripeReader | Device::LightPen) => {}
            WriteControlData(Device::Base) => self.write_control(data),
            WriteDataLoadCursor(Device::Base) => {
                let body = if count_frame(data.first().copied()) > 0 { &data[1..] } else { data };
                for &b in body {
                    let a = self.writable(self.address_counter)?;
                    self.regen[a] = b;
                    self.address_counter += 1;
                }
                self.cursor = self.address_counter;
            }
            WriteDataLoadCursor(Device::Indicators) => {
                if let Some(&b) = data.last() {
                    self.indicators = b;
                }
            }
            Clear(Device::Base) => {
                let (from, to) = self.limits(self.address_counter, self.reference)?;
                self.regen[from..=to].iter_mut().for_each(|b| *b = 0);
            }
            SearchNextAttribute(Device::Base) => {
                let from = self.valid(self.address_counter)?;
                let at = self.regen[from..].iter().position(|&b| is_attribute(b)).ok_or(Exception::NullOrAttribute)?;
                self.reference = ((from + at) as u16).wrapping_sub(1);
            }
            SearchNextNull(Device::Base) => {
                let (from, to) = self.limits(self.address_counter, self.reference)?;
                let at = self.regen[from..=to].iter().position(|&b| b == 0).ok_or(Exception::NullOrAttribute)?;
                self.reference = ((from + at) as u16).wrapping_sub(1);
            }
            SearchGeneral(Device::Base) if self.model.extended => self.search_general(data)?,
            MoveData(Device::Base) => self.move_data(false)?,
            Exchange(Device::Base) => self.move_data(true)?,
            InsertCharacter(Device::Base) => {
                let (from, to) = self.limits(self.address_counter, self.reference)?;
                if self.regen[to] != 0 {
                    return Err(Exception::NullOrAttribute);
                }
                self.regen.copy_within(from..to, from + 1);
                self.regen[from] = data[0];
                self.address_counter += 1;
                self.cursor = self.address_counter;
            }
            ReadDeviceId(d) => {
                let id = match d {
                    Device::Base => BASE_ID,
                    Device::Keyboard => self.model.keyboard_id,
                    Device::Model => self.model.model_id,
                    _ => 0,
                };
                self.waiting = Some(Waiting::Read(Read::DeviceId(id)));
            }
            ReadRegisters(Device::Base) => self.waiting = Some(Waiting::Read(Read::Registers)),
            ReadRegisters(Device::Indicators) => self.waiting = Some(Waiting::Read(Read::Logout)),
            ReadData(Device::Model) if self.model.extended => self.waiting = Some(Waiting::Read(Read::ModelData)),
            ReadData(Device::Base) if self.model.extended => {
                let from = self.valid(self.address_counter)? as u16;
                self.waiting = Some(Waiting::Read(Read::Span { from, to: from, advance: true }));
            }
            ReadBetweenLimits(Device::Base) => {
                let (from, to) = self.limits(self.address_counter, self.reference)?;
                self.waiting = Some(Waiting::Read(Read::Span { from: from as u16, to: to as u16, advance: true }));
            }
            ReadToEndOfLine(Device::Base) => {
                let from = self.valid(self.address_counter)?;
                let cols = self.size().1;
                // the line's end, or the buffer's where the counter is past the presentation space
                let to = ((from / cols + 1) * cols - 1).min(self.regen.len() - 1);
                self.waiting = Some(Waiting::Read(Read::Span { from: from as u16, to: to as u16, advance: true }));
            }
            ReadToEndOfField(Device::Base) => {
                let from = self.valid(self.address_counter)?;
                if is_attribute(self.regen[from]) {
                    return Err(Exception::NullOrAttribute);
                }
                let at = self.regen[from..].iter().position(|&b| is_attribute(b)).ok_or(Exception::NullOrAttribute)?;
                self.waiting = Some(Waiting::Read(Read::Span { from: from as u16, to: (from + at - 1) as u16, advance: true }));
            }
            ReadImmediateField(Device::Base) => {
                let from = self.valid(word(data))?;
                if is_attribute(self.regen[from]) {
                    return Err(Exception::NullOrAttribute);
                }
                let end = self.regen[from..].iter().position(|&b| is_attribute(b)).map_or(self.regen.len(), |at| from + at);
                self.waiting = Some(Waiting::Read(Read::Span { from: from as u16, to: (end - 1) as u16, advance: false }));
            }
            WriteData(Device::Base) => {
                let at = self.valid(self.address_counter)? as u16;
                self.waiting = Some(Waiting::Write { at, advance: true });
            }
            WriteImmediateData(Device::Base) => {
                let at = self.valid(word(data))? as u16;
                self.waiting = Some(Waiting::Write { at, advance: false });
            }
            _ => return Err(Exception::InvalidCommand),
        }
        Ok(())
    }

    /// Write Control Data (2.4.4; 12.4.4 for the second frame).
    fn write_control(&mut self, data: &[u8]) {
        let b = data[0];
        self.control.cursor_hidden = b & 0x80 != 0;
        self.control.cursor_blink = b & 0x20 != 0;
        // bit 11: reverse screen, unused on the 5292 family (8.6)
        self.control.reverse_screen = b & 0x08 != 0 && !self.model.colors;
        self.control.clicker_off = b & 0x02 != 0;
        if b & 0x01 != 0 {
            self.control.alarms += 1;
        }
        if b & 0x04 != 0 && self.exception != Some(Exception::PowerOn) {
            self.exception = None;
        }
        if let Some(&second) = data.get(1) {
            if self.model.sizes.len() > 1 {
                self.wide = second & 0x10 != 0;
                self.control.message_line = second & 0x01 != 0;
            }
        }
    }

    /// Search General (12.4.7): from the start register to the stop register, both inclusive and in
    /// either direction, for a byte that matches the object under the mask (or the first that does
    /// not).  Its position goes to the target register; none found is an operation exception and
    /// leaves the registers as they were.
    fn search_general(&mut self, data: &[u8]) -> Result<(), Exception> {
        let (how, object, mask) = (data[0], data[1], data[2]);
        let (target, stop, start) = (how >> 4 & 3, how >> 2 & 3, how & 3);
        // the reserved register and stop conditions
        if how & 0x80 != 0 || [target, stop, start].contains(&3) {
            return Err(Exception::InvalidCommand);
        }
        let register = |n: u8| match n {
            0 => self.address_counter,
            1 => self.reference,
            _ => self.cursor,
        };
        let (from, to) = (self.valid(register(start))?, self.valid(register(stop))?);
        let on_match = how & 0x40 == 0;
        let hit = |a: &usize| ((self.regen[*a] ^ object) & mask == 0) == on_match;
        let found = if from <= to { (from..=to).find(hit) } else { (to..=from).rev().find(hit) };
        let at = found.ok_or(Exception::NullOrAttribute)? as u16;
        match target {
            0 => self.address_counter = at,
            1 => self.reference = at,
            _ => self.cursor = at,
        }
        Ok(())
    }

    /// Move Data, or Exchange (2.4.22-2.4.23): address counter to cursor, inclusive, onto the
    /// reference counter, upward when the address counter starts at or below the cursor.
    fn move_data(&mut self, exchange: bool) -> Result<(), Exception> {
        let (mut a, c, mut r) = (self.valid(self.address_counter)?, self.valid(self.cursor)?, self.valid(self.reference)?);
        let up = a <= c;
        loop {
            if r >= self.regen.len() {
                self.address_counter = a as u16;
                self.reference = r as u16;
                return Err(Exception::Overrun);
            }
            if exchange {
                self.regen.swap(a, r);
            } else {
                self.regen[r] = self.regen[a];
            }
            let done = a == c;
            if up {
                a += 1;
                r += 1;
            } else {
                a = a.wrapping_sub(1);
                r = r.wrapping_sub(1);
            }
            if done {
                break;
            }
        }
        self.address_counter = a as u16;
        self.reference = r as u16;
        Ok(())
    }

    fn valid(&self, at: u16) -> Result<usize, Exception> {
        let a = usize::from(at);
        if a < self.regen.len() {
            Ok(a)
        } else {
            Err(Exception::InvalidRegister)
        }
    }

    fn writable(&self, at: u16) -> Result<usize, Exception> {
        self.valid(at).map_err(|_| Exception::Overrun)
    }

    fn limits(&self, from: u16, to: u16) -> Result<(usize, usize), Exception> {
        let (f, t) = (self.valid(from)?, self.valid(to)?);
        if f > t {
            return Err(Exception::InvalidRegister);
        }
        Ok((f, t))
    }
}

/// Data frames a command takes from the queue load; `next` is the frame after it (Write Data and
/// Load Cursor's count), and `extended` is the 3180-2 family's.
fn operands(command: Command, next: Option<u8>, extended: bool) -> usize {
    use Command::*;
    match command {
        LoadAddressCounter(_) | LoadCursor(_) | LoadReference(_) | ReadImmediateField(_) | WriteImmediateData(_) => 2,
        InsertCharacter(_) | SetMode(_) | LoadShadowCursor => 1,
        SearchGeneral(_) => 3,
        // 12.4.4.1 bit 8: a second frame follows, on the 3180-2 family (on the 5292 the bit
        // suppresses the space between rows, 8.6)
        WriteControlData(_) => 1 + usize::from(extended && next.is_some_and(|b| b & 0x40 != 0)),
        // to the indicators: the one discrete indicators word (2.4.16.1), never a count frame
        WriteDataLoadCursor(Device::Indicators) => 1,
        WriteDataLoadCursor(_) => {
            let n = usize::from(count_frame(next));
            if n == 0 {
                1
            } else {
                1 + n
            }
        }
        _ => 0,
    }
}

/// Write Data and Load Cursor's count frame (2.4.16): `01`-`0E` counts the data frames that
/// follow; any other value is the single data frame itself (count 0 here).
fn count_frame(b: Option<u8>) -> u8 {
    b.filter(|n| (0x01..=0x0E).contains(n)).unwrap_or(0)
}

/// A field attribute (2.1.4.1, Figure 17).
fn is_attribute(b: u8) -> bool {
    (0x20..=0x3F).contains(&b)
}

fn command_byte(c: Command) -> u8 {
    match c {
        Command::ActivateWrite => 0x01,
        _ => 0x00,
    }
}

/// An ASCII digit or capital as EBCDIC (the logout's machine type and model).
fn ebcdic_digit(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => 0xF0 + (c - b'0'),
        b'A'..=b'I' => 0xC1 + (c - b'A'),
        b'J'..=b'R' => 0xD1 + (c - b'J'),
        b'S'..=b'Z' => 0xE2 + (c - b'S'),
        _ => 0x40,
    }
}

#[cfg(test)]
#[path = "twinax_station_tests.rs"]
mod tests;
