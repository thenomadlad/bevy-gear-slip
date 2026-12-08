//! The main menu: the first page, with a button for each of the others.

use bevy::prelude::*;

use super::{
    Screen,
    ui::{ButtonAction, button, page_column},
};

pub(super) fn plugin(app: &mut App) {
    app.add_systems(OnEnter(Screen::Menu), page.spawn());
}

fn page() -> impl Scene {
    let mut buttons = vec![
        button("Play", ButtonAction::GoTo(Screen::Play)),
        button("Demo", ButtonAction::GoTo(Screen::Demo)),
        button("Settings", ButtonAction::GoTo(Screen::Settings)),
    ];
    // a web page cannot close its own tab. `cfg!` (not `#[cfg]`) still compiles the push
    // on the web, so `Quit` and `mut` stay in use there.
    if cfg!(not(target_arch = "wasm32")) {
        buttons.push(button("Quit", ButtonAction::Quit));
    }

    page_column(Screen::Menu, "Gear Slip", buttons)
}
