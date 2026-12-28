//! A short identification followed by up to two pages of function keys.
use crate::system_status::LocoInfo;

#[derive(Debug, Clone)]
pub(super) struct Carousel {
    info: LocoInfo,
    page: u8,
    ticks: u8,
}

impl Carousel {
    pub(super) const fn new(info: LocoInfo) -> Self {
        Self {
            info,
            page: 0,
            ticks: 0,
        }
    }

    pub(super) fn tick(&mut self) -> bool {
        // Reuse the running display's 50 ms tick without redrawing each tick.
        self.ticks += 1;
        if self.ticks < 40 {
            return false;
        }
        self.ticks = 0;
        self.page += 1;
        true
    }

    pub(super) fn finished(&self) -> bool {
        self.page > 2
            || (self.page > 0 && self.info.icons[usize::from(self.page - 1) * 4].is_none())
    }

    #[cfg(target_arch = "riscv32")]
    pub(super) fn draw(&self, display: &mut super::Oled) {
        use super::{BinaryColor, FONT_6X10, MonoTextStyle, Point, RowText, Text, tn218};
        use core::fmt::Write;
        use embedded_graphics::{
            Drawable,
            image::{Image, ImageRaw},
        };
        let style = MonoTextStyle::new(&FONT_6X10, BinaryColor::On);
        let mut line = RowText::new();
        let name = core::str::from_utf8(&self.info.name)
            .unwrap_or_default()
            .trim_end_matches('\0');
        for c in name.chars() {
            line.push(if c.is_ascii_graphic() || c == ' ' {
                c
            } else {
                '?'
            })
            .ok();
        }
        if line.is_empty() {
            line.push_str("DCC-A").ok();
        }
        write!(line, "  #{:03}", self.info.address).ok();
        Text::new(&line, Point::new(2, 11), style)
            .draw(display)
            .ok();
        if self.page == 0 {
            Text::new("DCC-A", Point::new(49, 31), style)
                .draw(display)
                .ok();
            Text::new("Registrata", Point::new(34, 49), style)
                .draw(display)
                .ok();
            return;
        }
        let offset = usize::from(self.page - 1) * 4;
        for (x, slot) in [4, 36, 68, 100].into_iter().zip(&self.info.icons[offset..]) {
            let Some((function, code)) = *slot else { break };
            let Some(data) = tn218::bitmap(u16::from(code)) else {
                continue;
            };
            let raw = ImageRaw::<BinaryColor>::new(data, 24);
            Image::new(&raw, Point::new(x, 19)).draw(display).ok();
            line.clear();
            write!(line, "F{function}").ok();
            Text::new(
                &line,
                Point::new(x + 12 - i32::try_from(line.len()).unwrap_or(4) * 3, 57),
                style,
            )
            .draw(display)
            .ok();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::display::{DisplayEvent, DisplayModel, FaultCause, LedState};
    #[test]
    fn pages_last_two_seconds_and_empty_pages_are_skipped() {
        for (count, pages) in [(0, 1), (1, 2), (4, 2), (5, 3), (8, 3)] {
            let mut info = LocoInfo::default();
            info.icons[..count].fill(Some((3, 7)));
            let mut carousel = Carousel::new(info);
            for page in 1..=pages {
                assert!(!carousel.finished());
                for _ in 0..39 {
                    assert!(!carousel.tick());
                }
                assert!(carousel.tick());
                assert_eq!(carousel.page, page);
            }
            assert!(carousel.finished());
        }
    }
    #[test]
    fn a_short_or_estop_preempts_the_carousel() {
        for event in [
            DisplayEvent::Fault(FaultCause::TrackShort),
            DisplayEvent::SystemState(LedState::EstopActive),
        ] {
            let mut model = DisplayModel::new();
            model.apply(DisplayEvent::SystemState(LedState::Running));
            model.apply(DisplayEvent::LocoInfo(LocoInfo::default()));
            assert!(model.carousel.is_some());
            model.apply(event);
            assert!(model.carousel.is_none());
            model.apply(DisplayEvent::LocoInfo(LocoInfo::default()));
            assert!(model.carousel.is_none());
        }
    }
}
