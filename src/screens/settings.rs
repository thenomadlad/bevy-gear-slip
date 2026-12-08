//! Settings: a placeholder page, to fill in as the game grows.

use bevy::prelude::*;

use super::{
    Screen,
    ui::{ButtonAction, button, page_column},
};

pub(super) fn plugin(app: &mut App) {
    app.add_systems(OnEnter(Screen::Settings), page.spawn());
}

fn page() -> impl Scene {
    let buttons = vec![button("Back", ButtonAction::GoTo(Screen::Menu))];
    page_column(Screen::Settings, "Settings", buttons)
}
