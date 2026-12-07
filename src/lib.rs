use bevy::{asset::AssetMetaCheck, prelude::*};

use crate::graphics::{
    gear::{Gear, Link, Placement, meshed_angle, place_train},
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
fn example_gear(gear: Placement, velocity: f32) -> impl Scene {
    let (body, hub) = if velocity != 0.0 {
        (PALETTE[2], PALETTE[0])
    } else {
        (PALETTE[1], PALETTE[4])
    };
    // `bsn!` props take plain variables, not field paths
    let Placement { teeth, at, angle } = gear;

    bsn! {
        @Gear {
            @tooth_count: teeth,
            @body_color: body,
            @hub_color: hub,
            @angular_velocity: velocity,
            @angle: angle,
        }
        Transform::from_xyz(at.x, at.y, 0.0)
    }
}

/// A chain from `place_train`, as (gear, velocity): the first gear turns at `velocity`,
/// and the rest follow.
fn example_train(
    driver_teeth: u8,
    driver_at: Vec2,
    velocity: f32,
    links: &[Link],
) -> Vec<(Placement, f32)> {
    place_train(driver_teeth, driver_at, links)
        .into_iter()
        .enumerate()
        .map(|(i, gear)| (gear, if i == 0 { velocity } else { 0.0 }))
        .collect()
}

/// Spawns gears as the children of one parent, so a layout is one scene.
fn example_scene(gears: Vec<(Placement, f32)>) -> impl Scene {
    let gears: Vec<_> = gears
        .into_iter()
        .map(|(gear, velocity)| example_gear(gear, velocity))
        .collect();

    bsn! {
        Transform
        Visibility
        Children [ {gears} ]
    }
}

/// A zig-zag chain of 10 gears; only the first one is a driver.
/// With 12 teeth on the driver and 8 on the last gear, the end turns at -1.5x.
#[expect(dead_code, reason = "kept to switch back to")]
fn long_chain() -> impl Scene {
    // Each link alternates about 30° up and 30° down, so that gears two steps apart never touch.
    let links = [
        Link {
            teeth: 6,
            after_tooth: 1,
        },
        Link {
            teeth: 10,
            after_tooth: 3,
        },
        Link {
            teeth: 8,
            after_tooth: 7,
        },
        Link {
            teeth: 6,
            after_tooth: 3,
        },
        Link {
            teeth: 12,
            after_tooth: 4,
        },
        Link {
            teeth: 8,
            after_tooth: 5,
        },
        Link {
            teeth: 10,
            after_tooth: 6,
        },
        Link {
            teeth: 6,
            after_tooth: 4,
        },
        Link {
            teeth: 8,
            after_tooth: 5,
        },
    ];

    example_scene(example_train(12, Vec2::new(-1440.0, -100.0), 1.0, &links))
}

/// Debug layout: three scenes on the top row, two on the bottom row.
fn examples_testing() -> impl Scene {
    let mut gears = Vec::new();

    // 1. Pair: 12 drives 6, so the follower turns twice as fast, the other way.
    let o = Vec2::new(-1300.0, 500.0);
    gears.extend(example_train(
        12,
        o - Vec2::X * 200.0,
        1.0,
        &[Link {
            teeth: 6,
            after_tooth: 0,
        }],
    ));

    // 2. Chain through an idler, with a clockwise driver: the last gear matches the driver exactly.
    let o = Vec2::new(0.0, 500.0);
    gears.extend(example_train(
        10,
        o - Vec2::X * 350.0,
        -1.0,
        &[
            Link {
                teeth: 6,
                after_tooth: 0,
            },
            Link {
                teeth: 10,
                after_tooth: 4,
            },
        ],
    ));

    // 3. Branch at odd angles: tests the phase snap off the horizontal.
    //    A branch is a second chain from the same driver; skip that driver the second time.
    let driver = Vec2::new(1150.0, 500.0);
    gears.extend(example_train(
        12,
        driver,
        1.0,
        &[Link {
            teeth: 8,
            after_tooth: 2,
        }],
    ));
    gears.extend(
        example_train(
            12,
            driver,
            1.0,
            &[Link {
                teeth: 6,
                after_tooth: 10,
            }],
        )
        .into_iter()
        .skip(1),
    );

    // 4. Unlinked: a near miss (40 px too far, must stay still) and a lone gear far away.
    let o = Vec2::new(-650.0, -500.0);
    let mut near_miss = example_train(
        8,
        o - Vec2::X * 400.0,
        1.0,
        &[Link {
            teeth: 8,
            after_tooth: 0,
        }],
    );
    let driver_at = near_miss[0].0.at;
    let follower = &mut near_miss[1].0;
    let driver_to_follower = (follower.at - driver_at).normalize();
    follower.at += driver_to_follower * 40.0;
    gears.extend(near_miss);
    gears.extend(example_train(6, o + Vec2::X * 450.0, 0.0, &[]));

    // 5. Odd loop: three gears that all mesh can never turn, so the train jams and nothing
    //    turns, the driver too. The chain lines up driver -> b, and c on the third corner
    //    lines up with b; the closing mesh c -> driver cannot also line up.
    let mut odd_loop = example_train(
        8,
        Vec2::new(650.0, -500.0),
        1.0,
        &[Link {
            teeth: 8,
            after_tooth: 0,
        }],
    );
    let (driver, b) = (odd_loop[0].0, odd_loop[1].0);
    let driver_to_b = b.at - driver.at;
    let c_at = driver.at + Vec2::from_angle(60f32.to_radians()).rotate(driver_to_b);
    let c = Placement {
        teeth: 8,
        at: c_at,
        angle: meshed_angle(b.at, b.angle, b.teeth, c_at, 8),
    };
    odd_loop.push((c, 0.0));
    gears.extend(odd_loop);

    example_scene(gears)
}
