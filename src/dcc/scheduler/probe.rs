//! RCN-218 §6.3. Each physical command carries a fresh capture identifier.
//! Only an observed cutout can advance the sequence. Lost observations
//! restart at ReadBlock so GetDataStart always has its selection context.
use dcc_protocol::DccPacket;
use embassy_time::{Duration, Instant};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Stage {
    #[default]
    Off,
    Read,
    Start,
    Passed,
    Blocked,
}

#[derive(Default)]
pub(super) struct Probe {
    stage: Stage,
    id: u32,
    first_id: u32,
    deadline: Option<Instant>,
    activity: bool,
}

impl Probe {
    fn advance_id(&mut self) {
        self.id = (self.id % 0x7fff_ffff) + 1;
        self.deadline = None;
    }

    pub(super) fn power_on(&mut self) {
        self.advance_id();
        self.first_id = self.id;
        self.stage = Stage::Read;
        self.activity = false;
    }

    pub(super) fn power_off(&mut self) {
        self.stage = Stage::Off;
        self.activity = false;
        self.deadline = None;
    }

    pub(super) fn passed(&self) -> bool {
        self.stage == Stage::Passed
    }

    pub(super) fn blocked(&self) -> bool {
        self.activity
    }

    pub(super) fn packet(&mut self, now: Instant) -> Option<DccPacket> {
        if let Some(deadline) = self.deadline {
            if now < deadline {
                return None;
            }
            self.stage = if self.activity {
                Stage::Blocked
            } else {
                Stage::Read
            };
            self.advance_id();
        }
        match self.stage {
            Stage::Read => Some(DccPacket::ProbeReadBlock(self.id)),
            Stage::Start => Some(DccPacket::GetDataStart(self.id)),
            Stage::Off | Stage::Passed | Stage::Blocked => None,
        }
    }

    pub(super) fn emitted(&mut self, packet: DccPacket, now: Instant) {
        if packet.probe_id() == Some(self.id) {
            self.deadline = Some(now + Duration::from_millis(300));
        }
    }

    pub(super) fn observed(&mut self, result: u32) {
        let id = result >> 1;
        if id == 0 || self.stage == Stage::Off {
            return;
        }
        // A delayed quiet cutout cannot pass a retry. Activity from any
        // attempt in this same power session still disqualifies the track.
        let in_session = if self.first_id <= self.id {
            (self.first_id..=self.id).contains(&id)
        } else {
            id >= self.first_id || id <= self.id
        };
        if result & 1 != 0 && in_session {
            self.activity = true;
            if self.stage == Stage::Passed {
                self.stage = Stage::Blocked;
            }
        }
        if self.deadline.is_none() || id != self.id {
            return;
        }
        self.stage = match self.stage {
            Stage::Read => Stage::Start,
            Stage::Start if self.activity => Stage::Blocked,
            Stage::Start => Stage::Passed,
            Stage::Off | Stage::Passed | Stage::Blocked => return,
        };
        self.advance_id();
    }
}
