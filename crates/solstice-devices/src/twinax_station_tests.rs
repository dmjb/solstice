use super::*;

const AT: u8 = 3;

/// One controller message to station `AT`: every frame addressed, the last one (of two or more)
/// the end of message.
fn msg(bytes: &[u8]) -> Vec<Frame> {
    let n = bytes.len();
    bytes
        .iter()
        .enumerate()
        .map(|(i, &b)| if n > 1 && i + 1 == n { Frame::last(b) } else { Frame::new(AT, b) })
        .collect()
}

fn bytes(frames: &[Frame]) -> Vec<u8> {
    frames.iter().map(|f| f.byte()).collect()
}

const POLL: u8 = 0x10;
const POLL_ACK: u8 = 0x30;
const SET_MODE: u8 = 0x13;
const EOQ: u8 = 0x62;
const LAC: u8 = 0x15;
const LRC: u8 = 0x07;
const LCR: u8 = 0x17;
const WDLC: u8 = 0x11;

fn station(devtype: &str, model: &str) -> TwinaxStation {
    TwinaxStation::new(lookup(devtype, model).unwrap(), AT)
}

/// A station past power on: Set Mode, then polled until not busy.
fn ready(devtype: &str, model: &str) -> TwinaxStation {
    let mut s = station(devtype, model);
    s.receive(&msg(&[SET_MODE, 0x00, EOQ]));
    s.receive(&msg(&[POLL]));
    s
}

fn poll(s: &mut TwinaxStation, b: u8) -> (u8, Option<u8>) {
    let r = s.receive(&msg(&[b]));
    assert!(r.last().unwrap().station() == END_OF_MESSAGE, "{r:?}");
    (r[0].byte(), r.get(1).map(|f| f.byte()))
}

#[test]
fn a_frame_carries_its_address_byte_parity_and_stop_bit() {
    let f = Frame::new(5, 0xA7);
    assert_eq!((f.station(), f.byte()), (5, 0xA7));
    assert!(f.sound());
    assert_eq!(f.0 & 1, 1, "the stop bit");
    assert_eq!(f.0 & 0xE000, 0, "the fill bits");
    for bit in 1..13 {
        assert!(!Frame(f.0 ^ (1 << bit)).sound(), "bit {bit} flipped");
    }
    assert_eq!(Frame::last(0).station(), END_OF_MESSAGE);
}

#[test]
fn command_bytes_decode_as_figure_18_names_them() {
    assert_eq!(Command::decode(0x10), Command::Poll { reset_parity: false, ack: false });
    assert_eq!(Command::decode(0x30), Command::Poll { reset_parity: false, ack: true });
    assert_eq!(Command::decode(0x50), Command::Poll { reset_parity: true, ack: false });
    assert_eq!(Command::decode(0x62), Command::EndOfQueue);
    assert_eq!(Command::decode(0x00), Command::ActivateRead);
    assert_eq!(Command::decode(0x01), Command::ActivateWrite);
    assert_eq!(Command::decode(0x15), Command::LoadAddressCounter(Device::Base));
    assert_eq!(Command::decode(0x17), Command::LoadCursor(Device::Base));
    assert_eq!(Command::decode(0x51), Command::WriteDataLoadCursor(Device::Indicators));
    assert_eq!(Command::decode(0x2C), Command::ReadDeviceId(Device::Keyboard));
    assert_eq!(Command::decode(0x8C), Command::ReadDeviceId(Device::Model));
    assert_eq!(Command::decode(0x92), Command::Reset(Device::StripeReader));
    assert_eq!(Command::decode(0x5C), Command::ReadRegisters(Device::Indicators));
    assert_eq!(Command::decode(0x0F), Command::LoadShadowCursor);
    assert_eq!(Command::decode(0x0D), Command::SearchGeneral(Device::Base));
    assert_eq!(Command::decode(0x0B), Command::Undefined(0x0B));
}

#[test]
fn power_on_answers_one_frame_with_power_on_exception_until_set_mode() {
    let mut s = station("3196", "A1");
    let r = s.receive(&msg(&[POLL]));
    assert_eq!(r.len(), 1);
    assert_eq!(r[0].station(), END_OF_MESSAGE, "a one-frame response is the end of message");
    assert_eq!(r[0].byte(), 0x0E, "exception 111, level 0");
    s.receive(&msg(&[0x05, 0x04, EOQ]));
    assert_eq!(s.exception(), Some(Exception::PowerOn), "Write Control Data does not clear power on");
    s.receive(&msg(&[SET_MODE, 0x00, EOQ]));
    assert_eq!(poll(&mut s, POLL), (0x01, Some(0x00)), "two frames from level 1, no exception");
}

#[test]
fn a_keystroke_moves_up_a_response_level_only_on_ack() {
    let mut s = ready("3196", "A1");
    s.key(0x1C);
    assert_eq!(poll(&mut s, POLL), (0x01, Some(0x00)), "without ACK the former response is resent");
    assert_eq!(poll(&mut s, POLL_ACK), (0x00, Some(0x1C)), "ACK: the new level carries the key");
    assert_eq!(poll(&mut s, POLL), (0x00, Some(0x1C)), "resent until acknowledged");
    assert_eq!(poll(&mut s, POLL_ACK), (0x00, Some(0x00)), "acknowledged, no new key: the level stays");
    assert_eq!(poll(&mut s, POLL_ACK), (0x00, Some(0x00)), "polling on with ACK shows no news");
}

#[test]
fn a_fifth_keystroke_is_an_overrun_reported_as_ff() {
    let mut s = ready("3196", "A1");
    for k in [0x1C, 0x32, 0x21, 0x23, 0x2B] {
        s.key(k);
    }
    assert!(s.control().clicker_off, "the clicker stops at an overrun");
    let keys: Vec<u8> = (0..6).map(|_| poll(&mut s, POLL_ACK).1.unwrap()).collect();
    assert_eq!(keys, [0x1C, 0x32, 0x21, 0x23, 0xFF, 0x00]);
}

#[test]
fn read_device_id_answers_after_activate_read() {
    let mut s = ready("3196", "A1");
    for (cmd, id) in [(0x0C, 0xC2), (0x8C, 0x10), (0x2C, 0x82), (0x4C, 0x00)] {
        assert!(s.receive(&msg(&[cmd])).is_empty());
        assert_eq!(poll(&mut s, POLL).0 & 0x8E, 0, "not busy, no exception before the activate");
        let r = s.receive(&msg(&[0x00]));
        assert_eq!(bytes(&r), [id], "command {cmd:02X}");
        assert_eq!(r[0].station(), END_OF_MESSAGE);
        assert_eq!(poll(&mut s, POLL).0 & 0x80, 0x80, "busy after an activate");
        assert_eq!(poll(&mut s, POLL).0 & 0x80, 0, "done by the next poll, with no queue load");
    }
    let mut old = ready("5251", "11");
    old.receive(&msg(&[0x8C]));
    assert_eq!(bytes(&old.receive(&msg(&[0x00]))), [0x00], "the 5251-11's model ID");
}

#[test]
fn write_data_and_load_cursor_takes_a_count_frame() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0x50, WDLC, 0x03, 0xC1, 0xC2, 0xC3, EOQ]));
    assert_eq!(&s.regen()[0x50..0x53], [0xC1, 0xC2, 0xC3]);
    assert_eq!(s.registers(), (0x53, 0x53, 0));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[WDLC, 0x22, EOQ]));
    assert_eq!(s.regen()[0x53], 0x22, "a lone data frame needs no count");
    assert_eq!(s.registers().1, 0x54);
}

#[test]
fn write_data_and_load_cursor_to_the_indicators_sets_them() {
    let mut s = ready("3196", "A1");
    // the indicators take one data word, never a count frame: 0x02 alone is input inhibited
    s.receive(&msg(&[0x51, indicator::INPUT_INHIBITED, EOQ]));
    assert_eq!(s.indicators(), 0x02);
    assert_eq!(s.exception(), None);
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[0x51, indicator::INPUT_INHIBITED | indicator::INSERT, EOQ]));
    assert_eq!(s.indicators(), 0x0A);
    assert_eq!(s.registers(), (0, 0, 0), "the indicators move no register");
}

#[test]
fn after_eoq_only_poll_is_taken_until_a_poll_answers_not_busy() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0x10, EOQ]));
    s.receive(&msg(&[LAC, 0x00, 0x20, EOQ]));
    assert_eq!(s.registers().0, 0x10, "the second load arrived before a poll: ignored");
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0x00, 0x20, EOQ]));
    assert_eq!(s.registers().0, 0x20);
}

#[test]
fn write_data_stores_the_activate_writes_frames() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0xA0, 0x1E]));
    assert_eq!(poll(&mut s, POLL).0 & 0x8E, 0);
    s.receive(&msg(&[0x01, 0xE3, 0xE6, 0xC9, 0xD5]));
    assert_eq!(&s.regen()[0xA0..0xA4], [0xE3, 0xE6, 0xC9, 0xD5]);
    assert_eq!(s.registers().0, 0xA4, "the address counter follows the data");
    assert_eq!(s.registers().1, 0, "Write Data leaves the cursor");
    s.receive(&msg(&[0x1D, 0x01, 0x00, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[0x01, 0x40, 0x40]));
    assert_eq!(&s.regen()[0x100..0x102], [0x40, 0x40]);
    assert_eq!(s.registers().0, 0xA4, "Write Immediate Data leaves the address counter");
}

#[test]
fn read_registers_returns_address_counter_cursor_and_reference_high_first() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x01, 0x23, LCR, 0x04, 0x56, LRC, 0x07, 0x89, 0x1C]));
    s.receive(&msg(&[POLL]));
    let r = s.receive(&msg(&[0x00]));
    assert_eq!(bytes(&r), [0x01, 0x23, 0x04, 0x56, 0x07, 0x89]);
    assert!(r[..5].iter().all(|f| f.station() == AT) && r[5].station() == END_OF_MESSAGE);
}

#[test]
fn read_between_limits_reads_and_advances_the_address_counter() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0x00, WDLC, 0x04, 0x20, 0xC1, 0xC2, 0xC3, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0x00, 0x01, LRC, 0x00, 0x03, 0x1A]));
    s.receive(&msg(&[POLL]));
    assert_eq!(bytes(&s.receive(&msg(&[0x00]))), [0xC1, 0xC2, 0xC3]);
    assert_eq!(s.registers().0, 0x04);
}

#[test]
fn clear_nulls_the_range_and_a_bad_range_is_an_invalid_register_exception() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0x00, WDLC, 0x04, 0xC1, 0xC2, 0xC3, 0xC4, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0x00, 0x01, LRC, 0x00, 0x02, 0x12, EOQ]));
    assert_eq!(&s.regen()[..4], [0xC1, 0, 0, 0xC4]);
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0x00, 0x09, LRC, 0x00, 0x02, 0x12, LCR, 0x00, 0x30, EOQ]));
    assert_eq!(s.exception(), Some(Exception::InvalidRegister));
    assert_eq!(poll(&mut s, POLL).0, 0x0C | 0x01, "exception 110 in bits 11-13");
    assert_eq!(s.registers().1, 4, "the rest of the queue load (Load Cursor 0x30) was dropped");
    s.receive(&msg(&[LAC, 0x00, 0x00, EOQ]));
    assert_eq!(s.registers().0, 0x09, "only Poll, Set Mode, Reset and WCD while an exception stands");
    s.receive(&msg(&[0x05, 0x04, EOQ]));
    assert_eq!(s.exception(), None, "WCD bit 12 resets it");
}

#[test]
fn search_next_attribute_and_null_leave_the_position_minus_one_in_the_reference() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0x00, WDLC, 0x05, 0xC1, 0xC2, 0x22, 0xC3, 0xC4, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0x00, 0x00, 0x04, EOQ]));
    assert_eq!(s.registers(), (0, 5, 1), "the attribute at 2");
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LRC, 0x00, 0x09, 0x14, EOQ]));
    assert_eq!(s.registers().2, 4, "the first null at 5");
}

/// A 3180-2 with `C1 C2 C3 C2 00` at 10, its address counter 10, reference 13 and cursor 12.
fn searchable() -> TwinaxStation {
    let mut s = ready("3180", "2");
    s.receive(&msg(&[LAC, 0, 10, WDLC, 4, 0xC1, 0xC2, 0xC3, 0xC2, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0, 10, LRC, 0, 13, LCR, 0, 12, EOQ]));
    s.receive(&msg(&[POLL]));
    s
}

const SEARCH: u8 = 0x0D;

#[test]
fn search_general_puts_the_position_of_a_match_in_the_target_register() {
    // registers() is (address counter, cursor, reference); the first frame is the stop condition,
    // then the target, stop and start registers, two bits each
    for (how, object, mask, registers, what) in [
        (0b00_10_01_00, 0xC2, 0xFF, (10, 11, 13), "address counter up to reference, into the cursor"),
        (0b00_00_01_00, 0xC3, 0xFF, (12, 12, 13), "into the address counter"),
        (0b00_01_01_10, 0xC2, 0xFF, (10, 12, 13), "from the cursor: the stop position is searched too"),
        (0b00_01_00_01, 0xC2, 0xFF, (10, 12, 13), "down from the reference: the start position is searched too"),
        (0b00_01_00_10, 0xC2, 0xFF, (10, 12, 11), "down from the cursor to the address counter"),
        (0b00_01_00_01, 0xC1, 0xFF, (10, 12, 10), "down to the stop position"),
        (0b01_10_01_00, 0xC1, 0xFF, (10, 11, 13), "stop on mismatch"),
        (0b00_10_01_00, 0x03, 0x0F, (10, 12, 13), "only the mask's bits are compared"),
    ] {
        let mut s = searchable();
        s.receive(&msg(&[SEARCH, how, object, mask, EOQ]));
        assert_eq!((s.exception(), s.registers()), (None, registers), "{what}");
    }
}

#[test]
fn search_general_without_a_hit_or_with_a_bad_register_is_an_exception_and_moves_nothing() {
    let after = |s: &mut TwinaxStation, frames: &[u8]| {
        s.receive(&msg(frames));
        (s.exception(), s.registers())
    };
    let kept = (10, 12, 13);
    for (how, object, e) in [
        (0b00_10_01_00, 0xC9, Exception::NullOrAttribute),
        (0b00_10_01_00, 0x00, Exception::NullOrAttribute),
        (0b10_10_01_00, 0xC2, Exception::InvalidCommand),
        (0b11_10_01_00, 0xC2, Exception::InvalidCommand),
        (0b00_11_01_00, 0xC2, Exception::InvalidCommand),
        (0b00_10_11_00, 0xC2, Exception::InvalidCommand),
        (0b00_10_01_11, 0xC2, Exception::InvalidCommand),
    ] {
        assert_eq!(after(&mut searchable(), &[SEARCH, how, object, 0xFF, EOQ]), (Some(e), kept), "{how:08b}");
    }
    let mut s = searchable();
    s.receive(&msg(&[LRC, 0xFF, 0xFF, SEARCH, 0b00_10_01_00, 0xC2, 0xFF, EOQ]));
    assert_eq!(s.exception(), Some(Exception::InvalidRegister), "the stop register is past the buffer");
    let cut = after(&mut searchable(), &[SEARCH, 0b00_10_01_00, 0xC2]);
    assert_eq!(cut, (Some(Exception::InvalidCommand), kept), "a parameter frame is missing");
    let keyboard = after(&mut searchable(), &[0x20 | SEARCH, 0b00_10_01_00, 0xC2, 0xFF, EOQ]);
    assert_eq!(keyboard, (Some(Exception::InvalidCommand), kept), "the base alone takes it");
    let mut old = ready("5251", "11");
    old.receive(&msg(&[SEARCH, 0b00_10_01_00, 0xC2, 0xFF, EOQ]));
    assert_eq!(old.exception(), Some(Exception::InvalidCommand), "the 5251-11 does not know it");
}

#[test]
fn insert_character_shifts_up_to_the_null_at_the_reference() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0x00, WDLC, 0x03, 0xC1, 0xC3, 0xC4, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0x00, 0x01, LRC, 0x00, 0x03, 0x03, 0xC2, EOQ]));
    assert_eq!(&s.regen()[..5], [0xC1, 0xC2, 0xC3, 0xC4, 0x00]);
    assert_eq!(s.registers().1, 0x02, "the cursor follows the insert");
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[LAC, 0x00, 0x00, LRC, 0x00, 0x02, 0x03, 0xC0, EOQ]));
    assert_eq!(s.exception(), Some(Exception::NullOrAttribute), "no null at the reference");
}

#[test]
fn move_data_rolls_a_row_up() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 80, WDLC, 0x02, 0xC1, 0xC2, EOQ]));
    s.receive(&msg(&[POLL]));
    // row 2 (80..=159) onto row 1: address counter 80, cursor 159, reference 0
    s.receive(&msg(&[LAC, 0x00, 80, LCR, 0x00, 159, LRC, 0x00, 0x00, 0x06, EOQ]));
    assert_eq!(&s.regen()[..2], [0xC1, 0xC2]);
    assert_eq!(s.registers(), (160, 159, 80));
}

#[test]
fn an_activate_without_a_preactivate_or_an_undefined_command_is_an_exception() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[0x00]));
    assert_eq!(s.exception(), Some(Exception::InvalidActivate));
    s.receive(&msg(&[0x05, 0x04, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[0x0B, EOQ]));
    assert_eq!(s.exception(), Some(Exception::InvalidCommand));
    let mut t = ready("3196", "A1");
    t.receive(&msg(&[0x22, EOQ]));
    assert_eq!(t.exception(), Some(Exception::InvalidCommand), "Reset to the keyboard");
}

#[test]
fn more_than_sixteen_frames_overrun_the_queue() {
    let mut s = ready("3196", "A1");
    let mut load = vec![LAC, 0, 0, WDLC, 0x0E];
    load.extend([0xC1; 14]);
    load.push(EOQ);
    s.receive(&msg(&load));
    assert_eq!(s.exception(), Some(Exception::Overrun));
    assert_eq!(s.regen()[0], 0);
}

#[test]
fn a_parity_error_stops_the_station_until_a_poll_resets_it() {
    let mut s = ready("3196", "A1");
    let mut bad = msg(&[LAC, 0x00, 0x10, EOQ]);
    bad[1] = Frame(bad[1].0 ^ 0x0002);
    assert!(s.receive(&bad).is_empty());
    assert_eq!(s.registers().0, 0);
    assert_eq!(poll(&mut s, POLL).0 & 0x40, 0x40, "line parity error");
    s.receive(&msg(&[LAC, 0x00, 0x10, EOQ]));
    assert_eq!(s.registers().0, 0, "commands are ignored meanwhile");
    assert_eq!(poll(&mut s, 0x50).0 & 0x40, 0, "a poll with bit 8 resets it");
    s.receive(&msg(&[LAC, 0x00, 0x10, EOQ]));
    assert_eq!(s.registers().0, 0x10);
    let mut other = ready("3196", "A1");
    let mut garbled = vec![Frame(Frame::new(5, POLL).0 ^ 0x0004)];
    garbled.push(Frame::last(0));
    other.receive(&garbled);
    assert_eq!(poll(&mut other, POLL).0 & 0x40, 0x40, "a bad first frame reaches every station");
}

#[test]
fn a_message_to_another_station_is_not_ours() {
    let mut s = ready("3196", "A1");
    let load = [Frame::new(4, LAC), Frame::new(4, 0x00), Frame::last(0x40)];
    assert!(s.receive(&load).is_empty());
    assert_eq!(s.registers().0, 0);
    assert!(s.receive(&[Frame::new(4, POLL)]).is_empty());
}

#[test]
fn write_control_data_second_frame_picks_27_by_132_on_a_3180_only() {
    let mut s = ready("3180", "2");
    assert_eq!(s.size(), (24, 80));
    s.receive(&msg(&[0x05, 0x40 | 0x20, 0x10 | 0x01, EOQ]));
    assert_eq!(s.size(), (27, 132));
    assert!(s.control().cursor_blink && s.control().message_line);
    let mut t = ready("3196", "A1");
    t.receive(&msg(&[0x05, 0x40, 0x10, EOQ]));
    assert_eq!(t.size(), (24, 80), "the 3196 has one screen size");
    assert_eq!(t.exception(), None);
}

#[test]
fn the_3180_family_logs_29_frames_and_loads_a_shadow_cursor() {
    let mut s = ready("3180", "2");
    s.receive(&msg(&[0x0F, 5, 0x5C]));
    assert_eq!(s.shadow_row(), Some(5));
    s.receive(&msg(&[POLL]));
    let r = bytes(&s.receive(&msg(&[0x00])));
    assert_eq!(r.len(), 29);
    assert_eq!(&r[5..11], [0xF3, 0xF1, 0xF8, 0xF0, 0xF0, 0xF2], "3180 02 in EBCDIC");
    let mut old = ready("5251", "11");
    old.receive(&msg(&[0x0F, 5, EOQ]));
    assert_eq!(old.exception(), Some(Exception::InvalidCommand), "the 5251-11 has no shadow cursor");
    old.receive(&msg(&[0x05, 0x04, EOQ]));
    old.receive(&msg(&[POLL]));
    old.receive(&msg(&[0x5C]));
    old.receive(&msg(&[POLL]));
    assert_eq!(old.receive(&msg(&[0x00])).len(), 6);
}

#[test]
fn reset_returns_the_station_to_power_on() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[LAC, 0x00, 0x05, WDLC, 0xC1, EOQ]));
    s.receive(&msg(&[POLL]));
    s.receive(&msg(&[0x02]));
    assert_eq!(s.regen()[5], 0);
    assert_eq!(s.registers(), (0, 0, 0));
    assert_eq!(poll(&mut s, POLL), (0x0E, None), "one frame, power on");
}

#[test]
fn every_twinax_row_is_a_catalog_station_with_its_own_model_id() {
    let names: Vec<String> = TWINAX_STATIONS.iter().map(|t| t.name()).collect();
    assert_eq!(names, ["3196-A1", "3180-2", "5251-11", "3179-2"]);
    assert_eq!(lookup("3196", "0A1").map(|t| t.model_id), Some(0x10));
    assert_eq!(lookup("3179", "2").map(|t| (t.model_id, t.keyboard_id, t.colors)), Some((0x40, 0x82, true)));
    assert_eq!(lookup("3180", "002").map(|t| t.model_id), Some(0x20));
    assert_eq!(lookup("3477", "FC"), None, "no 3477 at the cable yet");
    for t in &TWINAX_STATIONS {
        let (r, c) = t.sizes[t.sizes.len() - 1];
        assert!(t.storage >= r * c, "{}", t.name());
    }
}

#[test]
fn read_data_to_the_model_id_gives_sixteen_frames_on_a_3196() {
    let mut s = ready("3196", "A1");
    s.receive(&msg(&[0x88]));
    s.receive(&msg(&[POLL]));
    let r = bytes(&s.receive(&msg(&[0x00])));
    assert_eq!(r.len(), 16);
    assert_eq!(&r[..2], [0x10, 0xFF], "model ID, style data");
    let mut old = ready("5251", "11");
    old.receive(&msg(&[0x88, EOQ]));
    assert_eq!(old.exception(), Some(Exception::InvalidCommand), "a 5251-11 has no such read");
}

#[test]
fn the_station_counts_the_messages_addressed_to_it_for_system_available() {
    let mut s = station("3196", "A1");
    assert_eq!(s.addressed(), 0, "just powered on");
    s.receive(&msg(&[SET_MODE, 0x00, EOQ]));
    poll(&mut s, POLL);
    assert_eq!(s.addressed(), 2, "a command and a poll");
    let other: Vec<Frame> = vec![Frame::new(AT + 1, POLL)];
    s.receive(&other);
    assert_eq!(s.addressed(), 2, "a message to another station");
    let mut bad = msg(&[POLL]);
    bad[0] = Frame(bad[0].0 ^ 0x10);
    s.receive(&bad);
    assert_eq!(s.addressed(), 2, "a frame with bad parity");
}

#[test]
fn a_3179_2_is_a_5292_model_1_with_the_enhanced_keyboard() {
    let mut s = ready("3179", "2");
    for (cmd, id) in [(0x8C, 0x40), (0x2C, 0x82)] {
        s.receive(&msg(&[cmd]));
        assert_eq!(bytes(&s.receive(&msg(&[0x00]))), [id], "Read Device ID {cmd:02X} (Figures 39, 41)");
        poll(&mut s, POLL);
    }
    // a poll with bits 8 and 9 both set acknowledges, as on the other stations: the 2661's code
    // acknowledges with it (8.7's former-response rule is not kept, see `colors`)
    s.key(0x1C);
    assert_eq!(poll(&mut s, POLL | 0x40 | 0x20), (0x00, Some(0x1C)), "acknowledged: the key");
}

#[test]
fn a_3179_2_has_no_reverse_screen_and_answers_read_data_to_the_model_id() {
    const WCD: u8 = 0x05;
    // 8.6: Write Control Data's bit 11 (reverse screen) is unused on the 5292 family
    let mut c = ready("3179", "2");
    c.receive(&msg(&[WCD, 0x08, EOQ]));
    assert!(!c.control().reverse_screen);
    let mut m = ready("3196", "A1");
    m.receive(&msg(&[WCD, 0x08, EOQ]));
    assert!(m.control().reverse_screen, "a 3196 reverses the screen");
    // Read Data to the model ID, as the 2661's code asks of it: no exception, 16 frames
    poll(&mut c, POLL);
    c.receive(&msg(&[0x88]));
    assert_eq!(poll(&mut c, POLL).0 & 0x0E, 0, "no exception");
    let r = c.receive(&msg(&[0x00]));
    assert_eq!((r.len(), r[0].byte()), (16, 0x40));
}

#[test]
fn read_to_end_of_line_past_the_presentation_space_stops_at_the_buffers_end() {
    // a 3180-2 at its power-on 24 x 80 keeps 27 x 132 + 132 = 3696 bytes; 3690 is on "line" 46
    // of 80, whose end (3759) is past the buffer: the read is the six bytes to the end
    let mut s = ready("3180", "2");
    assert_eq!(s.regen().len(), 3696);
    s.receive(&msg(&[LAC, 0x0E, 0x6A, 0x0A]));
    s.receive(&msg(&[POLL]));
    assert_eq!(s.receive(&msg(&[0x00])).len(), 6);
}
