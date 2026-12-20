//! Persistent WiFi credential record codec and store policy.
//!
//! The store is written against `embedded-storage` NOR flash traits so the
//! production adapter can use `esp-storage` without a project-specific flash
//! abstraction.

use core::fmt;

use crate::credentials::WifiCredentials;
use embedded_storage::nor_flash::{NorFlash, NorFlashError, ReadNorFlash};

const MAGIC: &[u8; 7] = b"DCCWIFI";
const VERSION: u8 = 1;
const FLAG_FORCE_PROVISIONING: u8 = 0b0000_0001;
const VALID_FLAGS_MASK: u8 = FLAG_FORCE_PROVISIONING;
const SSID_MAX_LEN: usize = 32;
const PASSWORD_MAX_LEN: usize = 64;
const SECTOR_SIZE: usize = 4096;
#[expect(
    clippy::cast_possible_truncation,
    reason = "compile-time assertion proves the fixed offset or capacity fits"
)]
const SECTOR_SIZE_U32: u32 = {
    assert!(SECTOR_SIZE <= u32::MAX as usize);
    SECTOR_SIZE as u32
};
/// Bytes from the start of the region that the two slots occupy.
pub const STORE_SPAN: usize = 2 * SECTOR_SIZE;
const _: () = assert!(slot_offset(ConfigSlot::B) as usize + SECTOR_SIZE == STORE_SPAN);

// Record layout, shared by `encode_record` and `decode_record`.
const OFFSET_VERSION: usize = MAGIC.len();
const OFFSET_GENERATION: usize = OFFSET_VERSION + 1;
const OFFSET_FLAGS: usize = OFFSET_GENERATION + 4;
const OFFSET_SSID_LEN: usize = OFFSET_FLAGS + 1;
const OFFSET_PASSWORD_LEN: usize = OFFSET_SSID_LEN + 1;
const OFFSET_SSID: usize = OFFSET_PASSWORD_LEN + 1;
const OFFSET_PASSWORD: usize = OFFSET_SSID + SSID_MAX_LEN;
const RECORD_BODY_LEN: usize = OFFSET_PASSWORD + PASSWORD_MAX_LEN;
const RECORD_LEN: usize = (RECORD_BODY_LEN + 4).next_multiple_of(4);
const CHECKSUM_OFFSET: usize = RECORD_LEN - 4;

// esp-storage writes must be 4-byte aligned, and both slots must fit their
// own erase sector.
const _: () = assert!(RECORD_LEN.is_multiple_of(4));
const _: () = assert!(RECORD_LEN <= SECTOR_SIZE);

/// Failure of a [`WifiConfigStore`] operation; `E` is the flash backend error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StoreError<E> {
    /// Reading a slot failed.
    FlashRead(E),
    /// Erasing a slot failed.
    FlashErase(E),
    /// Writing a slot failed.
    FlashWrite(E),
    /// A slot holds data that is not a valid record.
    Corrupt,
    /// The flag cannot be changed because no credentials are stored.
    MissingCredentials,
}

impl<E> StoreError<E> {
    /// Return the original storage backend error, when this failure came from I/O.
    #[must_use]
    pub const fn backend_error(&self) -> Option<&E> {
        match self {
            Self::FlashRead(error) | Self::FlashErase(error) | Self::FlashWrite(error) => {
                Some(error)
            }
            Self::Corrupt | Self::MissingCredentials => None,
        }
    }
}

impl<E: fmt::Debug> fmt::Display for StoreError<E> {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FlashRead(error) => {
                write!(formatter, "WiFi configuration flash read failed: {error:?}")
            }
            Self::FlashErase(error) => {
                write!(
                    formatter,
                    "WiFi configuration flash erase failed: {error:?}"
                )
            }
            Self::FlashWrite(error) => {
                write!(
                    formatter,
                    "WiFi configuration flash write failed: {error:?}"
                )
            }
            Self::Corrupt => formatter.write_str("WiFi configuration is corrupt"),
            Self::MissingCredentials => formatter.write_str("WiFi credentials are missing"),
        }
    }
}

impl<E: core::error::Error + 'static> core::error::Error for StoreError<E> {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        self.backend_error()
            .map(|error| error as &(dyn core::error::Error + 'static))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ConfigSlot {
    A,
    B,
}

impl ConfigSlot {
    const fn inactive_after(self) -> Self {
        match self {
            Self::A => Self::B,
            Self::B => Self::A,
        }
    }
}

/// Persistent storage of the station credentials.
pub trait WifiCredentialsStore {
    /// Error of the flash backend.
    type Error: NorFlashError;

    /// Returns the stored credentials, or `None` when nothing is stored.
    ///
    /// # Errors
    ///
    /// [`StoreError::Corrupt`] when the newest record fails its checks, or
    /// the backend error of a failed read.
    fn load(&mut self) -> Result<Option<WifiCredentials>, StoreError<Self::Error>>;
    /// Stores `credentials` and clears the persistent setup flag, so the next
    /// boot joins the new network.
    ///
    /// # Errors
    ///
    /// The backend error of a failed read, erase or write.
    fn save(&mut self, credentials: &WifiCredentials) -> Result<(), StoreError<Self::Error>>;
    /// Forgets the stored credentials.
    ///
    /// No caller wires it yet: the provisioning flow overwrites rather than
    /// erasing. It is half of the store contract and the tests exercise it.
    fn clear(&mut self) -> Result<(), StoreError<Self::Error>>;
}

/// Persistent "open setup on the next boot" flag, kept beside the credentials.
pub trait ProvisioningFlagStore {
    /// Error of the flash backend.
    type Error: NorFlashError;

    /// Whether the next boot must open setup; `false` when nothing is stored.
    ///
    /// # Errors
    ///
    /// [`StoreError::Corrupt`] when the newest record fails its checks, or
    /// the backend error of a failed read.
    fn force_on_next_boot(&mut self) -> Result<bool, StoreError<Self::Error>>;
    /// Sets the flag.
    ///
    /// # Errors
    ///
    /// [`StoreError::MissingCredentials`] when no record exists to carry it,
    /// [`StoreError::Corrupt`], or the backend error of a failed access.
    fn set_force_on_next_boot(&mut self) -> Result<(), StoreError<Self::Error>>;
    /// Clears the flag; with no stored record this does nothing.
    ///
    /// # Errors
    ///
    /// [`StoreError::Corrupt`], or the backend error of a failed access.
    fn clear_force_on_next_boot(&mut self) -> Result<(), StoreError<Self::Error>>;
}

/// Credentials and setup flag in two alternating flash sectors.
///
/// Every write goes to the slot not holding the newest record, with a higher
/// generation, so a power cut during a write leaves the previous record
/// readable. The region handed in must span at least [`STORE_SPAN`] bytes.
#[derive(Debug)]
pub struct WifiConfigStore<F> {
    flash: F,
}

#[derive(Debug, PartialEq, Eq)]
struct StoredRecord {
    credentials: WifiCredentials,
    generation: u32,
    force_provisioning: bool,
}

#[derive(Debug, PartialEq, Eq)]
enum SlotState {
    Missing,
    Valid(StoredRecord),
    Corrupt,
}

#[derive(Debug, PartialEq, Eq)]
enum LatestRecord {
    Missing,
    Valid {
        slot: ConfigSlot,
        record: StoredRecord,
    },
    Corrupt,
}

impl<F> WifiConfigStore<F> {
    /// Wraps the flash region that holds the two slots.
    pub const fn new(flash: F) -> Self {
        Self { flash }
    }
}

impl<F> WifiCredentialsStore for WifiConfigStore<F>
where
    F: ReadNorFlash + NorFlash,
{
    type Error = F::Error;

    fn load(&mut self) -> Result<Option<WifiCredentials>, StoreError<Self::Error>> {
        match self.load_latest()? {
            LatestRecord::Missing => Ok(None),
            LatestRecord::Valid { record, .. } => Ok(Some(record.credentials)),
            LatestRecord::Corrupt => Err(StoreError::Corrupt),
        }
    }

    fn save(&mut self, credentials: &WifiCredentials) -> Result<(), StoreError<Self::Error>> {
        let latest = self.load_latest()?;
        let (slot, generation) = match latest {
            LatestRecord::Missing | LatestRecord::Corrupt => (ConfigSlot::A, 1),
            LatestRecord::Valid { slot, record } => {
                (slot.inactive_after(), next_generation(record.generation))
            }
        };

        // A successful save always clears any pending force-provisioning
        // flag: rebooting after saving must reach station mode.
        self.write_slot(slot, credentials, generation, false)
    }

    fn clear(&mut self) -> Result<(), StoreError<Self::Error>> {
        // Erase the inactive (older) slot first so a power loss between the
        // two erases cannot resurrect a stale record.
        let first = match self.load_latest()? {
            LatestRecord::Valid { slot, .. } => slot.inactive_after(),
            LatestRecord::Missing | LatestRecord::Corrupt => ConfigSlot::A,
        };
        self.erase_slot(first)?;
        self.erase_slot(first.inactive_after())?;
        Ok(())
    }
}

impl<F> ProvisioningFlagStore for WifiConfigStore<F>
where
    F: ReadNorFlash + NorFlash,
{
    type Error = F::Error;

    fn force_on_next_boot(&mut self) -> Result<bool, StoreError<Self::Error>> {
        match self.load_latest()? {
            LatestRecord::Missing => Ok(false),
            LatestRecord::Valid { record, .. } => Ok(record.force_provisioning),
            LatestRecord::Corrupt => Err(StoreError::Corrupt),
        }
    }

    fn set_force_on_next_boot(&mut self) -> Result<(), StoreError<Self::Error>> {
        self.update_force_flag(true)
    }

    fn clear_force_on_next_boot(&mut self) -> Result<(), StoreError<Self::Error>> {
        match self.update_force_flag(false) {
            // Clearing with no stored record is a no-op, not an error.
            Err(StoreError::MissingCredentials) => Ok(()),
            result => result,
        }
    }
}

impl<F> WifiConfigStore<F>
where
    F: ReadNorFlash + NorFlash,
{
    fn update_force_flag(&mut self, force_provisioning: bool) -> Result<(), StoreError<F::Error>> {
        match self.load_latest()? {
            LatestRecord::Missing => Err(StoreError::MissingCredentials),
            LatestRecord::Valid { slot, record } => {
                let next_slot = slot.inactive_after();
                self.write_slot(
                    next_slot,
                    &record.credentials,
                    next_generation(record.generation),
                    force_provisioning,
                )
            }
            LatestRecord::Corrupt => Err(StoreError::Corrupt),
        }
    }

    fn write_slot(
        &mut self,
        slot: ConfigSlot,
        credentials: &WifiCredentials,
        generation: u32,
        force_provisioning: bool,
    ) -> Result<(), StoreError<F::Error>> {
        let record = encode_record(credentials, generation, force_provisioning);
        self.erase_slot(slot)?;
        self.flash
            .write(slot_offset(slot), &record)
            .map_err(StoreError::FlashWrite)
    }

    fn load_latest(&mut self) -> Result<LatestRecord, StoreError<F::Error>> {
        let a = self.read_slot(ConfigSlot::A)?;
        let b = self.read_slot(ConfigSlot::B)?;
        Ok(select_latest(a, b))
    }

    fn read_slot(&mut self, slot: ConfigSlot) -> Result<SlotState, StoreError<F::Error>> {
        let mut record = [0xff; RECORD_LEN];
        self.flash
            .read(slot_offset(slot), &mut record)
            .map_err(StoreError::FlashRead)?;
        Ok(decode_slot(&record))
    }

    fn erase_slot(&mut self, slot: ConfigSlot) -> Result<(), StoreError<F::Error>> {
        let from = slot_offset(slot);
        self.flash
            .erase(from, from + SECTOR_SIZE_U32)
            .map_err(StoreError::FlashErase)
    }
}

const fn slot_offset(slot: ConfigSlot) -> u32 {
    match slot {
        ConfigSlot::A => 0,
        ConfigSlot::B => SECTOR_SIZE_U32,
    }
}

fn select_latest(a: SlotState, b: SlotState) -> LatestRecord {
    match (a, b) {
        (SlotState::Missing, SlotState::Missing) => LatestRecord::Missing,
        (SlotState::Valid(record), SlotState::Missing | SlotState::Corrupt) => {
            LatestRecord::Valid {
                slot: ConfigSlot::A,
                record,
            }
        }
        (SlotState::Missing | SlotState::Corrupt, SlotState::Valid(record)) => {
            LatestRecord::Valid {
                slot: ConfigSlot::B,
                record,
            }
        }
        (SlotState::Valid(a), SlotState::Valid(b)) => {
            if is_same_or_newer_generation(a.generation, b.generation) {
                LatestRecord::Valid {
                    slot: ConfigSlot::A,
                    record: a,
                }
            } else {
                LatestRecord::Valid {
                    slot: ConfigSlot::B,
                    record: b,
                }
            }
        }
        (SlotState::Corrupt, SlotState::Corrupt | SlotState::Missing)
        | (SlotState::Missing, SlotState::Corrupt) => LatestRecord::Corrupt,
    }
}

fn next_generation(generation: u32) -> u32 {
    generation.wrapping_add(1)
}

fn is_same_or_newer_generation(candidate: u32, current: u32) -> bool {
    candidate == current || candidate.wrapping_sub(current) < (1 << 31)
}

fn decode_slot(record: &[u8; RECORD_LEN]) -> SlotState {
    if is_empty_record(record) {
        return SlotState::Missing;
    }

    decode_record(record).map_or(SlotState::Corrupt, SlotState::Valid)
}

fn is_empty_record(record: &[u8; RECORD_LEN]) -> bool {
    record.iter().all(|byte| *byte == 0xff)
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "WifiCredentials validates SSID and password lengths against their small fixed capacities"
)]
fn encode_record(
    credentials: &WifiCredentials,
    generation: u32,
    force_provisioning: bool,
) -> [u8; RECORD_LEN] {
    let ssid = credentials.ssid().as_bytes();
    let password = credentials.password().as_bytes();
    debug_assert!(ssid.len() <= SSID_MAX_LEN);
    debug_assert!(password.len() <= PASSWORD_MAX_LEN);

    let mut record = [0u8; RECORD_LEN];
    record[..MAGIC.len()].copy_from_slice(MAGIC);
    record[OFFSET_VERSION] = VERSION;
    record[OFFSET_GENERATION..OFFSET_FLAGS].copy_from_slice(&generation.to_le_bytes());
    record[OFFSET_FLAGS] = u8::from(force_provisioning);
    record[OFFSET_SSID_LEN] = ssid.len() as u8;
    record[OFFSET_PASSWORD_LEN] = password.len() as u8;
    record[OFFSET_SSID..OFFSET_SSID + ssid.len()].copy_from_slice(ssid);
    record[OFFSET_PASSWORD..OFFSET_PASSWORD + password.len()].copy_from_slice(password);

    let checksum = checksum(&record[..CHECKSUM_OFFSET]);
    record[CHECKSUM_OFFSET..].copy_from_slice(&checksum.to_le_bytes());
    record
}

fn decode_record(record: &[u8]) -> Option<StoredRecord> {
    if record.len() < RECORD_LEN || &record[..MAGIC.len()] != MAGIC {
        return None;
    }
    if record[OFFSET_VERSION] != VERSION {
        return None;
    }

    let expected = u32::from_le_bytes(record[CHECKSUM_OFFSET..].try_into().ok()?);
    if checksum(&record[..CHECKSUM_OFFSET]) != expected {
        return None;
    }

    let flags = record[OFFSET_FLAGS];
    if flags & !VALID_FLAGS_MASK != 0 {
        return None;
    }

    let ssid_len = record[OFFSET_SSID_LEN] as usize;
    let password_len = record[OFFSET_PASSWORD_LEN] as usize;
    if ssid_len > SSID_MAX_LEN || password_len > PASSWORD_MAX_LEN {
        return None;
    }

    let ssid = core::str::from_utf8(&record[OFFSET_SSID..OFFSET_SSID + ssid_len]).ok()?;
    let password =
        core::str::from_utf8(&record[OFFSET_PASSWORD..OFFSET_PASSWORD + password_len]).ok()?;
    let credentials = WifiCredentials::new(ssid, password).ok()?;
    let generation = u32::from_le_bytes(record[OFFSET_GENERATION..OFFSET_FLAGS].try_into().ok()?);

    Some(StoredRecord {
        credentials,
        generation,
        force_provisioning: flags & FLAG_FORCE_PROVISIONING != 0,
    })
}

/// FNV-1a 32-bit hash (offset basis 0x811c9dc5, prime 0x01000193).
///
/// Detects flash corruption and torn writes; it is not a cryptographic
/// integrity check and does not need to be.
fn checksum(bytes: &[u8]) -> u32 {
    let mut hash = 0x811c_9dc5u32;
    for byte in bytes {
        hash ^= u32::from(*byte);
        hash = hash.wrapping_mul(0x0100_0193);
    }
    hash
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_storage::nor_flash::{ErrorType, NorFlashErrorKind};

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum MockFlashError {
        Read,
        Erase,
        Write,
        Bounds,
    }

    impl fmt::Display for MockFlashError {
        fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(formatter, "{self:?}")
        }
    }

    impl core::error::Error for MockFlashError {}

    impl NorFlashError for MockFlashError {
        fn kind(&self) -> NorFlashErrorKind {
            NorFlashErrorKind::Other
        }
    }

    #[derive(Debug)]
    struct MockFlash {
        sectors: [[u8; SECTOR_SIZE]; 2],
        /// `Some(n)`: the erase after `n` successful ones fails once.
        erases_before_failure: Option<u8>,
        fail_next_read: bool,
        fail_next_write: bool,
    }

    impl MockFlash {
        const fn erased() -> Self {
            Self {
                sectors: [[0xff; SECTOR_SIZE]; 2],
                erases_before_failure: None,
                fail_next_read: false,
                fail_next_write: false,
            }
        }

        fn sector_index(offset: u32) -> Result<usize, MockFlashError> {
            match offset {
                0 => Ok(0),
                x if x == SECTOR_SIZE_U32 => Ok(1),
                _ => Err(MockFlashError::Bounds),
            }
        }
    }

    impl ErrorType for MockFlash {
        type Error = MockFlashError;
    }

    impl ReadNorFlash for MockFlash {
        const READ_SIZE: usize = 1;

        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
            if self.fail_next_read {
                self.fail_next_read = false;
                return Err(MockFlashError::Read);
            }
            let sector = Self::sector_index(offset)?;
            if bytes.len() > SECTOR_SIZE {
                return Err(MockFlashError::Bounds);
            }
            bytes.copy_from_slice(&self.sectors[sector][..bytes.len()]);
            Ok(())
        }

        fn capacity(&self) -> usize {
            SECTOR_SIZE * 2
        }
    }

    impl NorFlash for MockFlash {
        const WRITE_SIZE: usize = 1;
        const ERASE_SIZE: usize = SECTOR_SIZE;

        fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
            match self.erases_before_failure {
                Some(0) => {
                    self.erases_before_failure = None;
                    return Err(MockFlashError::Erase);
                }
                Some(remaining) => self.erases_before_failure = Some(remaining - 1),
                None => {}
            }
            if to != from + SECTOR_SIZE_U32 {
                return Err(MockFlashError::Bounds);
            }
            let sector = Self::sector_index(from)?;
            self.sectors[sector] = [0xff; SECTOR_SIZE];
            Ok(())
        }

        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
            if self.fail_next_write {
                self.fail_next_write = false;
                return Err(MockFlashError::Write);
            }
            let sector = Self::sector_index(offset)?;
            self.sectors[sector][..bytes.len()].copy_from_slice(bytes);
            Ok(())
        }
    }

    fn credentials(ssid: &str, password: &str) -> WifiCredentials {
        WifiCredentials::new(ssid, password).unwrap()
    }

    #[test]
    fn missing_config_returns_none_and_force_flag_false() {
        let mut store = WifiConfigStore::new(MockFlash::erased());

        assert_eq!(store.load(), Ok(None));
        assert_eq!(store.force_on_next_boot(), Ok(false));
    }

    #[test]
    fn valid_record_round_trips_without_password_in_debug() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let credentials = credentials("DCC-Lab", "password123");

        assert_eq!(store.save(&credentials), Ok(()));
        let loaded = store.load().unwrap().unwrap();
        let debug = format!("{loaded:?}");

        assert_eq!(loaded.ssid(), "DCC-Lab");
        assert_eq!(loaded.password(), "password123");
        assert!(!debug.contains("password123"));
    }

    #[test]
    fn corrupt_magic_is_rejected() {
        let mut flash = MockFlash::erased();
        flash.sectors[0][..MAGIC.len()].copy_from_slice(b"BADWIFI");
        let mut store = WifiConfigStore::new(flash);

        assert_eq!(store.load(), Err(StoreError::Corrupt));
    }

    #[test]
    fn corrupt_checksum_is_rejected() {
        let credentials = credentials("DCC-Lab", "password123");
        let mut record = encode_record(&credentials, 1, false);
        record[20] ^= 0x55;
        let mut flash = MockFlash::erased();
        flash.sectors[0][..record.len()].copy_from_slice(&record);
        let mut store = WifiConfigStore::new(flash);

        assert_eq!(store.load(), Err(StoreError::Corrupt));
    }

    #[test]
    fn signed_record_still_needs_the_magic_and_in_range_lengths() {
        let record = encode_record(&credentials("DCC-Lab", "password123"), 1, false);
        let tamperings: [fn(&mut [u8; RECORD_LEN]); 3] = [
            |record| record[0] ^= 0x01,
            |record| record[OFFSET_SSID_LEN] = 0xff,
            |record| record[OFFSET_PASSWORD_LEN] = 0xff,
        ];
        for (index, tamper) in tamperings.iter().enumerate() {
            let mut tampered = record;
            tamper(&mut tampered);
            let checksum = checksum(&tampered[..CHECKSUM_OFFSET]);
            tampered[CHECKSUM_OFFSET..].copy_from_slice(&checksum.to_le_bytes());
            let mut flash = MockFlash::erased();
            flash.sectors[0][..RECORD_LEN].copy_from_slice(&tampered);
            let mut store = WifiConfigStore::new(flash);

            assert_eq!(store.load(), Err(StoreError::Corrupt), "tampering {index}");
        }
    }

    #[test]
    fn longest_credentials_round_trip() {
        let ssid = "s".repeat(32);
        let password = "p".repeat(63);
        let mut store = WifiConfigStore::new(MockFlash::erased());

        assert_eq!(store.save(&credentials(&ssid, &password)), Ok(()));
        let loaded = store.load().unwrap().unwrap();
        assert_eq!(
            (loaded.ssid(), loaded.password()),
            (ssid.as_str(), password.as_str())
        );
    }

    #[test]
    fn force_provisioning_flag_round_trips_and_clears() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let credentials = credentials("DCC-Lab", "password123");

        assert_eq!(store.save(&credentials), Ok(()));
        assert_eq!(store.set_force_on_next_boot(), Ok(()));
        assert_eq!(store.force_on_next_boot(), Ok(true));
        assert_eq!(store.clear_force_on_next_boot(), Ok(()));
        assert_eq!(store.force_on_next_boot(), Ok(false));
    }

    #[test]
    fn flag_clear_is_idempotent_when_missing() {
        let mut store = WifiConfigStore::new(MockFlash::erased());

        assert_eq!(store.clear_force_on_next_boot(), Ok(()));
    }

    #[test]
    fn setting_force_flag_requires_existing_credentials() {
        let mut store = WifiConfigStore::new(MockFlash::erased());

        assert_eq!(
            store.set_force_on_next_boot(),
            Err(StoreError::MissingCredentials)
        );
    }

    #[test]
    fn save_clears_pending_force_flag() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let old = credentials("DCC-Old", "password123");
        let new = credentials("DCC-New", "password456");

        assert_eq!(store.save(&old), Ok(()));
        assert_eq!(store.set_force_on_next_boot(), Ok(()));
        assert_eq!(store.save(&new), Ok(()));

        assert_eq!(store.force_on_next_boot(), Ok(false));
    }

    #[test]
    fn completed_save_selects_newer_generation() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let old = credentials("DCC-Old", "password123");
        let new = credentials("DCC-New", "password456");

        assert_eq!(store.save(&old), Ok(()));
        assert_eq!(store.save(&new), Ok(()));

        let loaded = store.load().unwrap().unwrap();
        assert_eq!(loaded.ssid(), "DCC-New");
        assert_eq!(loaded.password(), "password456");
    }

    #[test]
    fn interrupted_inactive_write_leaves_old_record_selected() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let old = credentials("DCC-Old", "password123");
        let new = credentials("DCC-New", "password456");

        assert_eq!(store.save(&old), Ok(()));
        store.flash.fail_next_write = true;
        assert_eq!(
            store.save(&new),
            Err(StoreError::FlashWrite(MockFlashError::Write))
        );

        let loaded = store.load().unwrap().unwrap();
        assert_eq!(loaded.ssid(), "DCC-Old");
        assert_eq!(loaded.password(), "password123");
    }

    #[test]
    fn interrupted_inactive_erase_leaves_old_record_selected() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let old = credentials("DCC-Old", "password123");
        let new = credentials("DCC-New", "password456");

        assert_eq!(store.save(&old), Ok(()));
        store.flash.erases_before_failure = Some(0);
        assert_eq!(
            store.save(&new),
            Err(StoreError::FlashErase(MockFlashError::Erase))
        );

        let loaded = store.load().unwrap().unwrap();
        assert_eq!(loaded.ssid(), "DCC-Old");
        assert_eq!(loaded.password(), "password123");
    }

    #[test]
    fn both_slots_corrupt_returns_corrupt() {
        let mut flash = MockFlash::erased();
        flash.sectors[0][0] = 0x12;
        flash.sectors[1][0] = 0x34;
        let mut store = WifiConfigStore::new(flash);

        assert_eq!(store.load(), Err(StoreError::Corrupt));
    }

    #[test]
    fn all_zero_slot_is_corrupt_not_missing() {
        let mut flash = MockFlash::erased();
        flash.sectors[0] = [0x00; SECTOR_SIZE];
        let mut store = WifiConfigStore::new(flash);

        assert_eq!(store.load(), Err(StoreError::Corrupt));
    }

    #[test]
    fn wrapped_generation_selects_newer_slot() {
        let older = encode_record(&credentials("DCC-Old", "password123"), u32::MAX, false);
        let newer = encode_record(&credentials("DCC-New", "password456"), 0, false);
        let mut flash = MockFlash::erased();
        flash.sectors[0][..older.len()].copy_from_slice(&older);
        flash.sectors[1][..newer.len()].copy_from_slice(&newer);
        let mut store = WifiConfigStore::new(flash);

        let loaded = store.load().unwrap().unwrap();
        assert_eq!(loaded.ssid(), "DCC-New");
        assert_eq!(loaded.password(), "password456");
    }

    #[test]
    fn clear_erases_saved_credentials() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let credentials = credentials("DCC-Lab", "password123");

        assert_eq!(store.save(&credentials), Ok(()));
        assert_eq!(store.clear(), Ok(()));
        assert_eq!(store.load(), Ok(None));
    }

    #[test]
    fn backend_error_is_preserved_and_exposed() {
        let mut flash = MockFlash::erased();
        flash.fail_next_read = true;
        let mut store = WifiConfigStore::new(flash);

        let error = store.load().unwrap_err();

        assert_eq!(error.backend_error(), Some(&MockFlashError::Read));
        assert_eq!(
            core::error::Error::source(&error).map(ToString::to_string),
            Some("Read".to_owned())
        );
        assert_eq!(error, StoreError::FlashRead(MockFlashError::Read));
    }

    #[test]
    fn clear_does_not_erase_when_the_active_slot_cannot_be_determined() {
        let mut flash = MockFlash::erased();
        flash.fail_next_read = true;
        let mut store = WifiConfigStore::new(flash);

        assert_eq!(
            store.clear(),
            Err(StoreError::FlashRead(MockFlashError::Read))
        );
    }

    #[test]
    fn clear_erases_the_inactive_slot_first() {
        let mut store = WifiConfigStore::new(MockFlash::erased());
        let old = credentials("DCC-Old", "password123");
        let new = credentials("DCC-New", "password456");

        // Three saves: the active record (DCC-New) lives in slot A, the
        // stale one (DCC-Old) in slot B, the case a fixed A-then-B erase
        // order gets wrong.
        assert_eq!(store.save(&old), Ok(()));
        assert_eq!(store.save(&old), Ok(()));
        assert_eq!(store.save(&new), Ok(()));

        // Fail the second erase: with the correct order (inactive B first)
        // only the stale record is gone and DCC-New survives. With the wrong
        // order the active slot A would be erased first and DCC-Old would
        // resurrect.
        store.flash.erases_before_failure = Some(1);
        assert_eq!(
            store.clear(),
            Err(StoreError::FlashErase(MockFlashError::Erase))
        );
        let survivor = store.load().unwrap().unwrap();
        assert_eq!(survivor.ssid(), "DCC-New");
    }
}
