//! Development tools for the game. This plugin is only enabled in dev builds.

use avian2d::debug_render::PhysicsDebugPlugin;
use bevy::{input::common_conditions::input_just_pressed, prelude::*};

pub(super) fn plugin(app: &mut App) {
    // Log `Screen` state transitions.
    app.add_plugins(PhysicsDebugPlugin)
        // .add_systems(Update, log_transitions::<Screen>)
        .add_systems(
            Update,
            toggle_debug_ui.run_if(input_just_pressed(TOGGLE_KEY)),
        );
}

const TOGGLE_KEY: KeyCode = KeyCode::Backquote;

fn toggle_debug_ui(mut options: ResMut<GlobalUiDebugOptions>) {
    options.toggle();
}
