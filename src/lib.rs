use bevy::{asset::AssetMetaCheck, prelude::*};

use crate::graphics::{
    gear::{Gear, meshing_distance},
    soot::SootBall,
};

mod graphics;
mod physics;

#[cfg(feature = "dev")]
mod dev_tools;

pub fn plugin(app: &mut App) {
    // Add Bevy plugins.
    app.add_plugins(
        DefaultPlugins
            .set(AssetPlugin {
                // Wasm builds will check for meta files (that don't exist) if this isn't set.
                // This causes errors and even panics on web build on itch.
                // See https://github.com/bevyengine/bevy_github_ci_template/issues/48.
                meta_check: AssetMetaCheck::Never,
                ..default()
            })
            .set(WindowPlugin {
                primary_window: Window {
                    title: "Gear Slip".to_string(),
                    fit_canvas_to_parent: true,
                    ..default()
                }
                .into(),
                ..default()
            }),
    )
    .add_plugins((physics::plugin,));

    // Add other plugins.
    #[cfg(feature = "dev")]
    app.add_plugins(dev_tools::plugin);

    // Spawn the main camera.
    app.add_systems(
        Startup,
        (camera.spawn(), examples_testing.spawn(), sootball.spawn()),
    );
}

fn sootball() -> impl Scene {
    bsn! {
        @SootBall
    }
}

fn camera() -> impl Scene {
    bsn! {
        #Camera
        Camera2d
        zoomed_out()
    }
}

/// Gears are 20 px of radius per tooth, so zoom out far enough to show all the examples.
fn zoomed_out() -> Projection {
    Projection::Orthographic(OrthographicProjection {
        scale: 3.2,
        ..OrthographicProjection::default_2d()
    })
}

/// Dark, muted tones: oxblood, olive drab, slate blue, dusky plum, dark ochre, rust.
const PALETTE: [Color; 6] = [
    Color::srgb_u8(0x7A, 0x4A, 0x52),
    Color::srgb_u8(0x5E, 0x6B, 0x4E),
    Color::srgb_u8(0x4E, 0x62, 0x73),
    Color::srgb_u8(0x5F, 0x50, 0x70),
    Color::srgb_u8(0x8A, 0x7A, 0x45),
    Color::srgb_u8(0x8A, 0x5A, 0x3F),
];

/// One gear for the debug scenes. A non-zero `velocity` makes it a driver (slate blue);
/// everything else is a follower (olive).
fn example_gear(teeth: u8, at: Vec2, velocity: f32) -> impl Scene {
    let (body, hub) = if velocity != 0.0 {
        (PALETTE[2], PALETTE[0])
    } else {
        (PALETTE[1], PALETTE[4])
    };

    bsn! {
        @Gear {
            @tooth_count: teeth,
            @body_color: body,
            @hub_color: hub,
            @angular_velocity: velocity,
        }
        Transform::from_xyz(at.x, at.y, 0.0)
    }
}

/// A zig-zag chain of 10 gears; only the first one is a driver.
/// With 12 teeth on the driver and 8 on the last gear, the end turns at -1.5x.
#[expect(dead_code, reason = "kept to switch back to")]
fn long_chain() -> impl Scene {
    const TEETH: [u8; 10] = [12, 6, 10, 8, 6, 12, 8, 10, 6, 8];

    let mut at = Vec2::new(-1440.0, -100.0);
    let mut gears = vec![example_gear(TEETH[0], at, 1.0)];
    for (i, pair) in TEETH.windows(2).enumerate() {
        // Alternate up and down by 30°, so that gears two steps apart never touch.
        let direction = if i % 2 == 0 { 30f32 } else { -30f32 };
        at += Vec2::from_angle(direction.to_radians()) * meshing_distance(pair[0], pair[1]);
        gears.push(example_gear(pair[1], at, 0.0));
    }

    bsn! {
        Transform
        Visibility
        Children [ {gears} ]
    }
}

/// Debug layout: three scenes on the top row, two on the bottom row.
fn examples_testing() -> impl Scene {
    let md = meshing_distance;
    let mut gears = Vec::new();

    // 1. Pair: 12 drives 6, so the follower turns twice as fast, the other way.
    let o = Vec2::new(-1300.0, 500.0);
    gears.push(example_gear(12, o - Vec2::X * md(12, 6) / 2.0, 1.0));
    gears.push(example_gear(6, o + Vec2::X * md(12, 6) / 2.0, 0.0));

    // 2. Chain through an idler, with a clockwise driver: the last gear matches the driver exactly.
    let o = Vec2::new(0.0, 500.0);
    gears.push(example_gear(10, o - Vec2::X * md(10, 6), -1.0));
    gears.push(example_gear(6, o, 0.0));
    gears.push(example_gear(10, o + Vec2::X * md(10, 6), 0.0));

    // 3. Branch at odd angles: tests the phase snap off the horizontal.
    let driver = Vec2::new(1150.0, 500.0);
    gears.push(example_gear(12, driver, 1.0));
    gears.push(example_gear(
        8,
        driver + Vec2::from_angle(45f32.to_radians()) * md(12, 8),
        0.0,
    ));
    gears.push(example_gear(
        6,
        driver + Vec2::from_angle(-60f32.to_radians()) * md(12, 6),
        0.0,
    ));

    // 4. Unlinked: a near miss (40 px too far, must stay still) and a lone gear far away.
    let o = Vec2::new(-650.0, -500.0);
    let driver = o - Vec2::X * 400.0;
    gears.push(example_gear(8, driver, 1.0));
    gears.push(example_gear(8, driver + Vec2::X * (md(8, 8) + 40.0), 0.0));
    gears.push(example_gear(6, o + Vec2::X * 450.0, 0.0));

    // 5. Odd loop: three gears that all mesh can never turn. The train jams, so all three
    //    stay still, the driver too. They keep their spawn angles, so the teeth overlap.
    let o = Vec2::new(650.0, -500.0);
    let r = md(8, 8) / 3f32.sqrt();
    for k in 0..3 {
        let at = o + Vec2::from_angle((90.0 + 120.0 * k as f32).to_radians()) * r;
        gears.push(example_gear(8, at, if k == 0 { 1.0 } else { 0.0 }));
    }

    bsn! {
        Transform
        Visibility
        Children [ {gears} ]
    }
}
