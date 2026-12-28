//! Check write support without transferring a single data byte.
use super::{
    CheckPhase, CheckRequest, CheckResult, DccPacket, InFlight, LogonCommand, LogonEvent,
    LogonTable, Reader, Stage, WriteCheck, reader::ReadResult,
};
use embassy_time::Instant;

impl LogonTable {
    pub(in crate::dcc::scheduler) fn start_check(
        &mut self,
        request: CheckRequest,
        now: Instant,
    ) -> Result<(), CheckResult> {
        if self.check.is_some()
            || self.in_flight.is_some()
            || self.reader.is_some()
            || self.entries.iter().any(|entry| entry.is_due(now))
        {
            return Err(CheckResult::Busy);
        }
        if now >= request.deadline || self.invitation.is_none() {
            return Err(CheckResult::Unavailable);
        }
        let (index, entry) = self
            .entries
            .iter()
            .enumerate()
            .find(|(_, entry)| {
                entry.uid == request.uid && entry.stage == Stage::Assigned && entry.spaces & 16 != 0
            })
            .ok_or(CheckResult::Unavailable)?;
        let address = entry.address.ok_or(CheckResult::Unavailable)?;
        self.reader = Some(Reader::new(index, address.value(), 16));
        self.check = Some(WriteCheck {
            request,
            entry: index,
            phase: CheckPhase::Reading,
        });
        Ok(())
    }

    pub(in crate::dcc::scheduler) fn take_check_result(&mut self) -> Option<(u32, CheckResult)> {
        self.check_result.take()
    }

    pub(super) fn finish_check(&mut self, result: CheckResult) {
        if let Some(check) = self.check.take() {
            self.reader = None;
            self.in_flight = None;
            self.check_result = Some((check.request.id, result));
        }
    }

    /// Revalidate a queued selection at emission time. A reannouncement,
    /// expired request or cancellation must revoke the earlier admission.
    pub(in crate::dcc::scheduler) fn authorize_check_packet(
        &mut self,
        packet: DccPacket,
        now: Instant,
    ) -> bool {
        if !matches!(packet, DccPacket::WriteBlock { .. } | DccPacket::SetDataEnd) {
            return true;
        }
        let Some(check) = self.check else {
            return false;
        };
        if !self
            .in_flight
            .is_some_and(|flight| flight.packet == packet && flight.deadline.is_none())
        {
            return false;
        }
        if packet == DccPacket::SetDataEnd {
            return matches!(check.phase, CheckPhase::Closing(_));
        }
        let entry = self.entries[check.entry];
        if now < check.request.deadline
            && entry.stage == Stage::Assigned
            && entry.uid == check.request.uid
            && entry.spaces & 16 != 0
            && matches!(check.phase, CheckPhase::Selecting(_))
        {
            return true;
        }
        self.finish_check(CheckResult::Unavailable);
        false
    }

    pub(super) fn check_packet(&mut self, now: Instant) -> Option<DccPacket> {
        let check = self.check?;
        let entry = self.entries[check.entry];
        // Once WriteBlock may have been sent, closing the selection takes
        // precedence over the request deadline and registration loss.
        if !matches!(check.phase, CheckPhase::Closing(_))
            && (now >= check.request.deadline
                || entry.stage != Stage::Assigned
                || entry.uid != check.request.uid)
        {
            self.finish_check(CheckResult::Unavailable);
            return None;
        }
        if !matches!(check.phase, CheckPhase::Closing(_))
            && self.entries.iter().any(|entry| entry.is_due(now))
        {
            self.finish_check(CheckResult::Busy);
            return None;
        }
        let packet = match check.phase {
            CheckPhase::Reading => self.reader.as_ref()?.packet(entry.uid),
            CheckPhase::Selecting(size) => DccPacket::WriteBlock {
                manufacturer_id: entry.uid.manufacturer_id,
                decoder_id: entry.uid.decoder_id,
                space: 4,
                size,
            },
            CheckPhase::Closing(_) => DccPacket::SetDataEnd,
        };
        self.in_flight = Some(InFlight {
            entry: check.entry,
            command: packet.logon_command(),
            packet,
            deadline: None,
        });
        Some(packet)
    }

    pub(super) fn read_finished(
        &mut self,
        entry: usize,
        result: &ReadResult,
    ) -> Option<LogonEvent> {
        self.reader = None;
        if let Some(check) = &mut self.check {
            if result.icons_read {
                // A zero-size allocation could be interpreted as a complete
                // empty write. Announce at least one valid icon pair instead.
                check.phase = CheckPhase::Selecting(result.icon_size.max(2));
            } else {
                self.finish_check(CheckResult::Unreadable);
            }
            return None;
        }
        Some(LogonEvent::Metadata {
            uid: self.entries[entry].uid,
            info: result.info,
            icons_read: result.icons_read,
        })
    }

    pub(super) fn write_selected(&mut self, result: CheckResult) {
        if self.take_answered(LogonCommand::WriteBlock).is_none() {
            return;
        }
        if result == CheckResult::Rejected {
            self.finish_check(result);
        } else if let Some(check) = &mut self.check {
            // A positive ACK opens the selection. Close it without SET_DATA.
            check.phase = CheckPhase::Closing(result);
        }
    }

    pub(super) fn write_closed(&mut self, bytes: [u8; 6]) {
        if self.take_answered(LogonCommand::SetDataEnd).is_none() {
            return;
        }
        let Some(WriteCheck {
            entry,
            phase: CheckPhase::Closing(result),
            ..
        }) = self.check
        else {
            return;
        };
        let result = if bytes == [2, 0, 0, 0, 0, 0] && self.entries[entry].stage == Stage::Assigned
        {
            result
        } else {
            CheckResult::Unconfirmed
        };
        self.finish_check(result);
    }
}
