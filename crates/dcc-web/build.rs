//! Keep the source pages directly previewable and inline CSS for the device.
use std::{env, fs, io, path::PathBuf};

fn main() -> io::Result<()> {
    println!("cargo:rerun-if-changed=pages");
    let out =
        PathBuf::from(env::var_os("OUT_DIR").ok_or_else(|| io::Error::other("missing OUT_DIR"))?);
    let css = fs::read_to_string("pages/common.css")?;
    assert!(
        !css.to_ascii_lowercase().contains("</style"),
        "common.css closes the embedded style element"
    );
    let style = format!("<style>\n{css}</style>");
    let link = r#"<link rel="stylesheet" href="common.css">"#;
    for page in ["wifi.html", "update.html"] {
        let html = fs::read_to_string(format!("pages/{page}"))?;
        assert_eq!(
            html.matches(link).count(),
            1,
            "{page} needs one shared stylesheet"
        );
        fs::write(out.join(page), html.replace(link, &style))?;
    }
    Ok(())
}
