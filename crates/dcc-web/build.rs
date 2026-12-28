//! Keep source pages directly previewable and embed compact CSS for the device.
use std::{env, fs, io, path::PathBuf};

fn inline_stylesheet(html: &str, filename: &str) -> io::Result<String> {
    let css = fs::read_to_string(format!("pages/{filename}"))?;
    assert!(
        !css.to_ascii_lowercase().contains("</style"),
        "{filename} closes the embedded style element"
    );
    let compact = minifier::css::minify(&css).map_err(io::Error::other)?;
    let link = format!(r#"<link rel="stylesheet" href="{filename}">"#);
    assert_eq!(
        html.matches(&link).count(),
        1,
        "expected one link to {filename}"
    );
    Ok(html.replace(&link, &format!("<style>{compact}</style>")))
}

fn main() -> io::Result<()> {
    println!("cargo:rerun-if-changed=pages");
    let out =
        PathBuf::from(env::var_os("OUT_DIR").ok_or_else(|| io::Error::other("missing OUT_DIR"))?);
    for page in ["wifi", "update", "icons", "invalid", "saved", "save-error"] {
        let html = fs::read_to_string(format!("pages/{page}.html"))?;
        let html = inline_stylesheet(&html, "common.css")?;
        let html = if matches!(page, "wifi" | "update" | "icons") {
            let html = inline_stylesheet(&html, "forms.css")?;
            inline_stylesheet(&html, &format!("{page}.css"))?
        } else {
            html
        };
        let html = if page == "icons" {
            html.replace("/* ICON_NAMES */[]", include_str!("pages/icon-names.json"))
        } else {
            html
        };
        fs::write(out.join(format!("{page}.html")), html)?;
    }
    Ok(())
}
