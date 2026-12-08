//! The play page: the board the soot ball moves across.

use bevy::{camera::ScalingMode, prelude::*};

use super::{
    Screen,
    demo::{ExampleGear, bounding_box, centered_at, example_scene, gears},
    ui::{ButtonAction, toolbar, toolbar_button},
};
use crate::graphics::{
    catalog::{motor, plain, then},
    gear::place_train,
    soot::SootBall,
};

pub(super) fn plugin(app: &mut App) {
    app.add_systems(
        OnEnter(Screen::Play),
        (
            board.spawn(),
            soot_ball.spawn(),
            page_toolbar.spawn(),
            fit_the_board_on_screen,
        ),
    );
}

fn board() -> impl Scene {
    bsn! {
        @{example_scene(board_gears())}
        ~{DespawnOnExit(Screen::Play)}
    }
}

fn soot_ball() -> impl Scene {
    bsn! {
        @SootBall
        ~{DespawnOnExit(Screen::Play)}
    }
}

fn page_toolbar() -> impl Scene {
    bsn! {
        @{toolbar(Screen::Play)}
        Children [
            @{toolbar_button("Menu", ButtonAction::GoTo(Screen::Menu))}
        ]
    }
}

/// Room around the board, in world units, and above it for the toolbar.
const MARGIN: f32 = 200.0;

/// Shows the whole board, at least, on any screen shape: wide or tall, it fits.
fn fit_the_board_on_screen(mut camera: Query<(&mut Projection, &mut Transform), With<Camera2d>>) {
    let Ok((mut projection, mut transform)) = camera.single_mut() else {
        return;
    };
    let board_size = bounding_box(&board_gears()).size();
    if let Projection::Orthographic(orthographic) = projection.as_mut() {
        orthographic.scale = 1.0;
        orthographic.scaling_mode = ScalingMode::AutoMin {
            min_width: board_size.x + 2.0 * MARGIN,
            min_height: board_size.y + 2.0 * MARGIN,
        };
    }
    // the board is centered on the origin
    transform.translation = Vec3::ZERO;
}

/// A zig-zag chain of 10 gears, centered on the origin; only the first one is a driver.
/// With 12 teeth on the driver and 8 on the last gear, the end turns at -1.5x.
fn board_gears() -> Vec<ExampleGear> {
    // Each link alternates about 30° up and 30° down, so that gears two steps apart never touch.
    let links = [
        then(0, 1, plain(6)),
        then(0, 3, plain(10)),
        then(0, 7, plain(8)),
        then(0, 3, plain(6)),
        then(0, 4, plain(12)),
        then(0, 5, plain(8)),
        then(0, 6, plain(10)),
        then(0, 4, plain(6)),
        then(0, 5, plain(8)),
    ];

    let chain = gears(place_train(Vec2::ZERO, motor(12, 1.0), &links));
    centered_at(Vec2::ZERO, chain)
}
