//! Static HTML served from flash. Network and device operations belong to the callers.
#![no_std]

/// Wi-Fi setup form served in access point mode.
pub const SETUP_PAGE: &str = include_str!(concat!(env!("OUT_DIR"), "/wifi.html"));
/// DCC-A icon editor served by firmware with automatic logon enabled.
pub const ICON_PAGE: &str = include_str!(concat!(env!("OUT_DIR"), "/icons.html"));
/// Firmware upload page served on the local network.
pub const UPDATE_PAGE: &str = include_str!(concat!(env!("OUT_DIR"), "/update.html"));

/// Response to invalid Wi-Fi credentials.
pub const INVALID_FORM_PAGE: &str = include_str!(concat!(env!("OUT_DIR"), "/invalid.html"));
/// Response sent before rebooting with new credentials.
pub const SAVE_OK_PAGE: &str = include_str!(concat!(env!("OUT_DIR"), "/saved.html"));
/// Response after a failed flash write.
pub const SAVE_ERROR_PAGE: &str = include_str!(concat!(env!("OUT_DIR"), "/save-error.html"));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pages_embed_their_visual_assets() {
        for page in [
            SETUP_PAGE,
            UPDATE_PAGE,
            INVALID_FORM_PAGE,
            SAVE_OK_PAGE,
            SAVE_ERROR_PAGE,
        ] {
            assert!(page.contains("<style>"));
            for external in [".css", "stylesheet", "src=", "http://", "https://"] {
                assert!(
                    !page.contains(external),
                    "unexpected reference to {external}"
                );
            }
        }
    }

    #[test]
    fn setup_submits_the_fields_expected_by_the_portal() {
        assert!(SETUP_PAGE.contains(r#"<form method="post" action="/save">"#));
        assert!(SETUP_PAGE.contains(r#"name="ssid""#));
        assert!(SETUP_PAGE.contains(r#"name="password" type="password""#));
    }
}

#[cfg(test)]
extern crate std;

#[cfg(test)]
mod update_contract;
