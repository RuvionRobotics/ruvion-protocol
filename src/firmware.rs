//! The robot's side of a firmware update: which FIRMWARE_WRITE it takes and
//! how it answers, and when a FIRMWARE_APPLY may start the image. Where the
//! image goes is the robot's own business, behind [`ImageStore`].
//!
//! The host sends the image in pieces of [`FIRMWARE_CHUNK_MAX`] bytes, the
//! last one shorter, each at the offset the robot reports as `received`, and
//! repeats a piece until its answer comes. The robot takes a piece only where
//! the image so far ends, so what it holds is always the image's first
//! `received` bytes, and a repeat changes nothing. A piece of another image —
//! another `total_len` or `image_crc` — starts that one over, from offset 0.
//! Once the last byte is in, the robot checks the CRC of what it stored, read
//! back, not of what it received, and that what it stored is firmware for
//! the target at all ([`ImageStore::fits`]).
//!
//! The image a FIRMWARE_APPLY starts runs on trial, which INFO says
//! ([`crate::wire::FLAG_TRIAL`]). It stays once the host, having read that
//! INFO, sends FIRMWARE_CONFIRM with the build it read ([`confirm`]). How a
//! robot goes back to the firmware before when that does not come is its own
//! business.

use crate::wire::{
    FIRMWARE_CHUNK_MAX, FW_COMPLETE, FW_CONFIRMED, FW_FAIL_CRC, FW_FAIL_FLASH, FW_FAIL_IMAGE, FW_FAILED, FW_NONE,
    FW_RECEIVING, FW_REFUSE_BUILD, FW_REFUSE_INCOMPLETE, FW_REFUSE_NOT_IDLE, FW_REFUSE_OUT_OF_ORDER,
    FW_REFUSE_TOO_LARGE, FW_REFUSED, FirmwareAckMsg, FirmwareApplyMsg, FirmwareConfirmMsg, FirmwareWriteMsg,
};

/// Where a robot keeps an image while it arrives: for a controller, the flash
/// bank it does not run from.
pub trait ImageStore {
    /// The largest image it holds, in bytes.
    fn capacity(&self) -> u32;
    /// Makes room for a new image of `total_len` bytes, forgetting any other.
    fn begin(&mut self, total_len: u32) -> Result<(), ()>;
    /// Stores `data` at `offset`. Called in order, each piece where the last
    /// ended; every piece but the last of the image is
    /// [`FIRMWARE_CHUNK_MAX`] bytes.
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), ()>;
    /// [`crate::wire::firmware_crc`] of the first `len` bytes as stored.
    fn crc(&mut self, len: u32) -> u32;
    /// Whether the first `len` bytes as stored are firmware for this target:
    /// asked once their CRC is right, before the image may be applied. A CRC
    /// only says the bytes arrived.
    fn fits(&mut self, len: u32) -> bool;
}

/// The answer to a FIRMWARE_CONFIRM for the robot's own firmware, which runs
/// build `running`, and whether a trial ends with it: true when the message
/// names that build and the firmware is on trial. The robot then makes the
/// firmware stay before it sends the answer; if that fails it answers
/// FW_FAILED with FW_FAIL_FLASH instead.
pub fn confirm(m: &FirmwareConfirmMsg, running: u32, on_trial: bool) -> (FirmwareAckMsg, bool) {
    let named = m.build_id == running;
    let ack = FirmwareAckMsg {
        token: m.token,
        arm: m.arm,
        drive: m.drive,
        status: if named { FW_CONFIRMED } else { FW_REFUSED },
        reason: if named { 0 } else { FW_REFUSE_BUILD },
        received: 0,
        total_len: 0,
        image_crc: 0,
    };
    (ack, named && on_trial)
}

/// One image arriving, or none.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct FirmwareReceiver {
    image: Option<Image>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Image {
    total_len: u32,
    image_crc: u32,
    received: u32,
    /// FW_RECEIVING, FW_COMPLETE or FW_FAILED.
    status: u8,
    reason: u8,
}

impl FirmwareReceiver {
    pub const fn new() -> Self {
        Self { image: None }
    }

    /// Takes one FIRMWARE_WRITE, `idle` saying whether the robot is in Idle
    /// with nothing else running, and gives its answer.
    pub fn write(&mut self, store: &mut impl ImageStore, m: &FirmwareWriteMsg, data: &[u8], idle: bool) -> FirmwareAckMsg {
        if !idle {
            return self.refuse(m.token, m.arm, m.drive, FW_REFUSE_NOT_IDLE);
        }
        if m.total_len > store.capacity() {
            return self.refuse(m.token, m.arm, m.drive, FW_REFUSE_TOO_LARGE);
        }
        let same = self.image.is_some_and(|i| (i.total_len, i.image_crc) == (m.total_len, m.image_crc));
        if !same || (m.offset == 0 && self.image.is_some_and(|i| i.status == FW_FAILED)) {
            if m.offset != 0 {
                self.image = None;
                return self.refuse(m.token, m.arm, m.drive, FW_REFUSE_OUT_OF_ORDER);
            }
            let mut image =
                Image { total_len: m.total_len, image_crc: m.image_crc, received: 0, status: FW_RECEIVING, reason: 0 };
            if store.begin(m.total_len).is_err() {
                image.status = FW_FAILED;
                image.reason = FW_FAIL_FLASH;
            }
            self.image = Some(image);
        }
        let Some(image) = self.image.as_mut() else {
            unreachable!("an image was just set");
        };
        let end = m.offset + data.len() as u32;
        if image.status != FW_RECEIVING || m.offset < image.received {
            // Failed, complete, or a repeat of a piece already in.
            return self.ack(m.token, m.arm, m.drive);
        }
        let whole = data.len() == FIRMWARE_CHUNK_MAX || end == image.total_len;
        if m.offset > image.received || !whole {
            return self.refuse(m.token, m.arm, m.drive, FW_REFUSE_OUT_OF_ORDER);
        }
        if store.write(m.offset, data).is_err() {
            image.status = FW_FAILED;
            image.reason = FW_FAIL_FLASH;
        } else {
            image.received = end;
            if end == image.total_len {
                if store.crc(end) != image.image_crc {
                    image.status = FW_FAILED;
                    image.reason = FW_FAIL_CRC;
                } else if !store.fits(end) {
                    image.status = FW_FAILED;
                    image.reason = FW_FAIL_IMAGE;
                } else {
                    image.status = FW_COMPLETE;
                }
            }
        }
        self.ack(m.token, m.arm, m.drive)
    }

    /// Takes one FIRMWARE_APPLY. True with the answer means: start the image
    /// now, once the answer is out. The answer then says FW_APPLYING.
    pub fn apply(&mut self, m: &FirmwareApplyMsg, idle: bool) -> (FirmwareAckMsg, bool) {
        if !idle {
            return (self.refuse(m.token, m.arm, m.drive, FW_REFUSE_NOT_IDLE), false);
        }
        let ready = self.image.is_some_and(|i| {
            i.status == FW_COMPLETE && (i.total_len, i.image_crc) == (m.total_len, m.image_crc)
        });
        if !ready {
            return (self.refuse(m.token, m.arm, m.drive, FW_REFUSE_INCOMPLETE), false);
        }
        let mut ack = self.ack(m.token, m.arm, m.drive);
        ack.status = crate::wire::FW_APPLYING;
        (ack, true)
    }

    /// The answer for a target this robot cannot update.
    pub fn no_target(token: u32, arm: crate::Arm, drive: u8) -> FirmwareAckMsg {
        Self::new().refuse(token, arm, drive, crate::wire::FW_REFUSE_NO_TARGET)
    }

    /// The answer to a FIRMWARE_WRITE or FIRMWARE_APPLY while the firmware
    /// that runs is on trial: it takes no other image, which would overwrite
    /// the one it could still go back to.
    pub fn on_trial(token: u32, arm: crate::Arm, drive: u8) -> FirmwareAckMsg {
        Self::new().refuse(token, arm, drive, crate::wire::FW_REFUSE_TRIAL)
    }

    fn ack(&self, token: u32, arm: crate::Arm, drive: u8) -> FirmwareAckMsg {
        match self.image {
            None => FirmwareAckMsg {
                token,
                arm,
                drive,
                status: FW_NONE,
                reason: 0,
                received: 0,
                total_len: 0,
                image_crc: 0,
            },
            Some(i) => FirmwareAckMsg {
                token,
                arm,
                drive,
                status: i.status,
                reason: i.reason,
                received: i.received,
                total_len: i.total_len,
                image_crc: i.image_crc,
            },
        }
    }

    fn refuse(&self, token: u32, arm: crate::Arm, drive: u8, reason: u8) -> FirmwareAckMsg {
        FirmwareAckMsg { status: FW_REFUSED, reason, ..self.ack(token, arm, drive) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Arm;
    use crate::wire::{FIRMWARE_ROBOT, FW_APPLYING, firmware_crc};

    struct Ram {
        bytes: [u8; 4096],
        fail_write_at: Option<u32>,
        writes: u32,
        foreign: bool,
    }

    impl Ram {
        fn new() -> Self {
            Self { bytes: [0xFF; 4096], fail_write_at: None, writes: 0, foreign: false }
        }
    }

    impl ImageStore for Ram {
        fn capacity(&self) -> u32 {
            self.bytes.len() as u32
        }
        fn begin(&mut self, _: u32) -> Result<(), ()> {
            self.bytes.fill(0xFF);
            Ok(())
        }
        fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), ()> {
            self.writes += 1;
            if self.fail_write_at == Some(offset) {
                return Err(());
            }
            self.bytes[offset as usize..offset as usize + data.len()].copy_from_slice(data);
            Ok(())
        }
        fn crc(&mut self, len: u32) -> u32 {
            firmware_crc(&self.bytes[..len as usize])
        }
        fn fits(&mut self, _: u32) -> bool {
            !self.foreign
        }
    }

    fn image(len: usize) -> Vec<u8> {
        (0..len).map(|i| (i * 7 + 3) as u8).collect()
    }

    fn write_msg(img: &[u8], offset: usize) -> FirmwareWriteMsg {
        FirmwareWriteMsg {
            token: 1,
            arm: Arm::Left,
            drive: FIRMWARE_ROBOT,
            total_len: img.len() as u32,
            image_crc: firmware_crc(img),
            offset: offset as u32,
        }
    }

    fn piece(img: &[u8], offset: usize) -> &[u8] {
        &img[offset..(offset + FIRMWARE_CHUNK_MAX).min(img.len())]
    }

    fn apply_msg(img: &[u8]) -> FirmwareApplyMsg {
        FirmwareApplyMsg {
            token: 2,
            arm: Arm::Left,
            drive: FIRMWARE_ROBOT,
            total_len: img.len() as u32,
            image_crc: firmware_crc(img),
        }
    }

    /// Send the whole image, every piece twice as a host repeating would.
    fn send(rx: &mut FirmwareReceiver, ram: &mut Ram, img: &[u8]) -> FirmwareAckMsg {
        let mut ack = None;
        for offset in (0..img.len()).step_by(FIRMWARE_CHUNK_MAX) {
            for _ in 0..2 {
                ack = Some(rx.write(ram, &write_msg(img, offset), piece(img, offset), true));
            }
        }
        ack.unwrap()
    }

    #[test]
    fn an_image_arrives_whole_and_can_be_applied() {
        let (mut rx, mut ram, img) = (FirmwareReceiver::new(), Ram::new(), image(2500));
        let ack = send(&mut rx, &mut ram, &img);
        assert_eq!((ack.status, ack.received), (FW_COMPLETE, 2500));
        assert_eq!(&ram.bytes[..2500], &img[..]);
        assert_eq!(ram.writes, 3, "a repeat writes nothing");
        let (ack, start) = rx.apply(&apply_msg(&img), true);
        assert!(start);
        assert_eq!(ack.status, FW_APPLYING);
    }

    #[test]
    fn only_the_next_piece_is_taken() {
        let (mut rx, mut ram, img) = (FirmwareReceiver::new(), Ram::new(), image(3000));
        rx.write(&mut ram, &write_msg(&img, 0), piece(&img, 0), true);
        let skipped = rx.write(&mut ram, &write_msg(&img, 2048), piece(&img, 2048), true);
        assert_eq!((skipped.status, skipped.reason, skipped.received), (FW_REFUSED, FW_REFUSE_OUT_OF_ORDER, 1024));
        let short = rx.write(&mut ram, &write_msg(&img, 1024), &img[1024..1500], true);
        assert_eq!((short.status, short.reason), (FW_REFUSED, FW_REFUSE_OUT_OF_ORDER));
        let next = rx.write(&mut ram, &write_msg(&img, 1024), piece(&img, 1024), true);
        assert_eq!((next.status, next.received), (FW_RECEIVING, 2048));
    }

    #[test]
    fn another_image_starts_over_and_only_from_its_start() {
        let (mut rx, mut ram) = (FirmwareReceiver::new(), Ram::new());
        let (a, b) = (image(2000), image(2100));
        rx.write(&mut ram, &write_msg(&a, 0), piece(&a, 0), true);
        let middle = rx.write(&mut ram, &write_msg(&b, 1024), piece(&b, 1024), true);
        assert_eq!((middle.status, middle.reason, middle.received), (FW_REFUSED, FW_REFUSE_OUT_OF_ORDER, 0));
        let ack = send(&mut rx, &mut ram, &b);
        assert_eq!((ack.status, ack.total_len), (FW_COMPLETE, 2100));
        // The first image cannot be applied any more.
        assert_eq!(rx.apply(&apply_msg(&a), true).0.reason, FW_REFUSE_INCOMPLETE);
    }

    #[test]
    fn a_wrong_crc_fails_and_a_new_start_recovers() {
        let (mut rx, mut ram, img) = (FirmwareReceiver::new(), Ram::new(), image(1500));
        let mut lying = write_msg(&img, 0);
        lying.image_crc ^= 1;
        rx.write(&mut ram, &lying, piece(&img, 0), true);
        let ack = rx.write(&mut ram, &FirmwareWriteMsg { offset: 1024, ..lying }, piece(&img, 1024), true);
        assert_eq!((ack.status, ack.reason), (FW_FAILED, FW_FAIL_CRC));
        assert!(!rx.apply(&FirmwareApplyMsg { image_crc: lying.image_crc, ..apply_msg(&img) }, true).1);
        assert_eq!(send(&mut rx, &mut ram, &img).status, FW_COMPLETE);
    }

    #[test]
    fn what_is_not_firmware_for_the_target_cannot_be_applied() {
        let (mut rx, mut ram, img) = (FirmwareReceiver::new(), Ram::new(), image(1500));
        ram.foreign = true;
        let ack = send(&mut rx, &mut ram, &img);
        assert_eq!((ack.status, ack.reason), (FW_FAILED, FW_FAIL_IMAGE));
        assert!(!rx.apply(&apply_msg(&img), true).1);
    }

    #[test]
    fn a_trial_ends_only_when_the_running_build_is_named() {
        let m = FirmwareConfirmMsg { token: 3, arm: Arm::Left, drive: FIRMWARE_ROBOT, build_id: 0xac56_b374 };
        let (ack, ends) = confirm(&m, 0xac56_b374, true);
        assert_eq!((ack.status, ack.token, ends), (FW_CONFIRMED, 3, true));
        // Not on trial: it stays as it did, and says so.
        assert_eq!(confirm(&m, 0xac56_b374, false), (ack, false));
        let (ack, ends) = confirm(&m, 0x1234_5678, true);
        assert_eq!((ack.status, ack.reason, ends), (FW_REFUSED, FW_REFUSE_BUILD, false));
    }

    #[test]
    fn a_flash_error_fails_the_image() {
        let (mut rx, mut ram, img) = (FirmwareReceiver::new(), Ram::new(), image(2500));
        ram.fail_write_at = Some(1024);
        let ack = send(&mut rx, &mut ram, &img);
        assert_eq!((ack.status, ack.reason, ack.received), (FW_FAILED, FW_FAIL_FLASH, 1024));
    }

    #[test]
    fn nothing_is_taken_or_applied_outside_idle_or_beyond_room() {
        let (mut rx, mut ram, img) = (FirmwareReceiver::new(), Ram::new(), image(1000));
        let busy = rx.write(&mut ram, &write_msg(&img, 0), &img, false);
        assert_eq!((busy.status, busy.reason), (FW_REFUSED, FW_REFUSE_NOT_IDLE));
        assert_eq!(ram.writes, 0);
        let big = image(5000);
        let ack = rx.write(&mut ram, &write_msg(&big, 0), piece(&big, 0), true);
        assert_eq!((ack.status, ack.reason), (FW_REFUSED, FW_REFUSE_TOO_LARGE));
        send(&mut rx, &mut ram, &img);
        let (ack, start) = rx.apply(&apply_msg(&img), false);
        assert_eq!((ack.reason, start), (FW_REFUSE_NOT_IDLE, false));
    }
}
