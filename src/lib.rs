use bevy::{asset::AssetMetaCheck, input::common_conditions::input_just_pressed, prelude::*};

use crate::{
    catalog::{
        FREE_COLOR, clutch, compound, compound_motor, fighting_motors, motor, motor_on, painted,
        plain, plain_on, then, tower, twin_motors,
    },
    graphics::{
        gear::{
            Gear, LockedTo, Placement, Rotor, RotorProps, meshed_angle, outer_radius, place_train,
        },
        soot::SootBall,
    },
};

mod catalog;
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
    )
    .add_systems(
        Update,
        toggle_clutches.run_if(input_just_pressed(KeyCode::KeyL)),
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

/// Gears are 20 px of radius per tooth, so zoom out far enough to show the whole examples grid.
fn zoomed_out() -> Projection {
    Projection::Orthographic(OrthographicProjection {
        scale: 4.8,
        ..OrthographicProjection::default_2d()
    })
}

/// Every rotor from the menu declares its own color by role (see `catalog`). Only the hub is
/// colored per gear: dark on a gear that drives, pale on one that follows, so it stands out
/// against the rotor under it.
const DRIVER_HUB: Color = Color::srgb_u8(0x4A, 0x22, 0x0B); // dark brown
const FOLLOWER_HUB: Color = Color::srgb_u8(0xE6, 0xEF, 0xEC); // pale mint
/// For a gear on a layer where nothing meshes with it: out of the plane, so a ghostly gray.
const GHOST_COLOR: Color = Color::srgb_u8(0x6E, 0x72, 0x78);

/// One gear in the examples. A clutch gear locks and unlocks its top rotor when you press L.
struct ExampleGear {
    placement: Placement,
    clutch: bool,
}

impl From<Placement> for ExampleGear {
    fn from(placement: Placement) -> Self {
        Self {
            placement,
            clutch: false,
        }
    }
}

fn gears(placements: Vec<Placement>) -> Vec<ExampleGear> {
    placements.into_iter().map(ExampleGear::from).collect()
}

/// Marks a gear whose top rotor locks to its bottom rotor when you press L, and lets go when
/// you press it again.
#[derive(Component, Default, Clone)]
struct ClutchDemo;

/// One gear for the debug scenes. Each rotor brings its own color; the hub is dark on a gear
/// that drives and pale on one that follows.
fn example_gear(gear: ExampleGear) -> impl Scene {
    let ExampleGear { placement, clutch } = gear;
    let is_driver = placement
        .rotors
        .iter()
        .any(|rotor| rotor.angular_velocity != 0.0);
    let hub = if is_driver { DRIVER_HUB } else { FOLLOWER_HUB };
    // only for a rotor that declares no color of its own
    let body = FREE_COLOR;
    // `bsn!` props take plain variables, not field paths
    let Placement { at, rotors } = placement;
    let clutch_or_none = clutch.then(|| bsn! { ClutchDemo });

    bsn! {
        @Gear {
            @rotors: rotors,
            @body_color: body,
            @hub_color: hub,
        }
        Transform::from_xyz(at.x, at.y, 0.0)
        @{clutch_or_none}
    }
}

/// Spawns gears as the children of one parent, so a layout is one scene.
fn example_scene(gears: Vec<ExampleGear>) -> impl Scene {
    let gears: Vec<_> = gears.into_iter().map(example_gear).collect();

    bsn! {
        Transform
        Visibility
        Children [ {gears} ]
    }
}

/// Moves a layout so that the middle of its bounding box sits at `center`.
fn centered_at(center: Vec2, mut gears: Vec<ExampleGear>) -> Vec<ExampleGear> {
    let mut lowest = Vec2::INFINITY;
    let mut highest = Vec2::NEG_INFINITY;
    for gear in &gears {
        let reach = gear
            .placement
            .rotors
            .iter()
            .map(|rotor| outer_radius(rotor.teeth))
            .fold(0.0, f32::max);
        lowest = lowest.min(gear.placement.at - Vec2::splat(reach));
        highest = highest.max(gear.placement.at + Vec2::splat(reach));
    }

    let middle = (lowest + highest) / 2.0;
    let middle_to_center = center - middle;
    for gear in &mut gears {
        gear.placement.at += middle_to_center;
    }
    gears
}

/// The size of one cell of the examples grid: big enough for the largest example.
const CELL: Vec2 = Vec2::new(1300.0, 1100.0);

/// The center of a cell. Four columns, left to right, and three rows, top to bottom, around
/// the origin.
fn cell(column: usize, row: usize) -> Vec2 {
    let x = (column as f32 - 1.5) * CELL.x;
    let y = (1.0 - row as f32) * CELL.y;
    Vec2::new(x, y)
}

/// The examples grid. Each example is built around the origin, then centered in its cell.
fn examples_testing() -> impl Scene {
    let examples: [fn() -> Vec<ExampleGear>; 12] = [
        pair,
        idler_chain,
        branch,
        near_miss_and_lone_gear,
        odd_loop,
        compound_step_up,
        two_motors_on_one_axle,
        layers_do_not_mesh,
        clutch_on_l,
        locked_motors_jam,
        tower_with_a_free_top,
        one_motor_two_layers,
    ];

    let all_gears = examples
        .iter()
        .enumerate()
        .flat_map(|(index, example)| centered_at(cell(index % 4, index / 4), example()))
        .collect();
    example_scene(all_gears)
}

/// A zig-zag chain of 10 gears; only the first one is a driver.
/// With 12 teeth on the driver and 8 on the last gear, the end turns at -1.5x.
#[expect(dead_code, reason = "kept to switch back to")]
fn long_chain() -> impl Scene {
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

    example_scene(gears(place_train(
        Vec2::new(-1440.0, -100.0),
        motor(12, 1.0),
        &links,
    )))
}

// --- row 1: single-rotor gears ---

/// 1. Pair: 12 drives 6, so the follower turns twice as fast, the other way.
fn pair() -> Vec<ExampleGear> {
    gears(place_train(
        Vec2::ZERO,
        motor(12, 1.0),
        &[then(0, 0, plain(6))],
    ))
}

/// 2. Chain through an idler, with a clockwise motor: the last gear matches the motor exactly.
fn idler_chain() -> Vec<ExampleGear> {
    let links = [then(0, 0, plain(6)), then(0, 4, plain(10))];
    gears(place_train(Vec2::ZERO, motor(10, -1.0), &links))
}

/// 3. Branch at odd angles: two chains from one motor; skip the motor the second time.
fn branch() -> Vec<ExampleGear> {
    let mut train = place_train(Vec2::ZERO, motor(12, 1.0), &[then(0, 2, plain(8))]);
    let second_branch = place_train(Vec2::ZERO, motor(12, 1.0), &[then(0, 10, plain(6))]);
    train.extend(second_branch.into_iter().skip(1));
    gears(train)
}

/// 4. Unlinked: a near miss (40 px too far, so it must stay still) and a lone gear.
fn near_miss_and_lone_gear() -> Vec<ExampleGear> {
    let mut train = place_train(Vec2::ZERO, motor(8, 1.0), &[then(0, 0, plain(8))]);
    // the motor sits at the origin, so the follower's position is also its direction
    let motor_to_follower = train[1].at.normalize();
    train[1].at += motor_to_follower * 40.0;

    train.push(Placement {
        at: Vec2::new(700.0, 150.0),
        rotors: plain(6),
    });
    gears(train)
}

// --- row 2: loops, stacks, and layers ---

/// 5. Odd loop: three gears that all mesh can never turn, so the train jams and nothing turns,
///    the motor too. The chain lines up motor -> b, and c on the third corner lines up with b;
///    the closing mesh c -> motor cannot also line up.
fn odd_loop() -> Vec<ExampleGear> {
    let mut train = place_train(Vec2::ZERO, motor(8, 1.0), &[then(0, 0, plain(8))]);
    let b_at = train[1].at;
    let b_rotor = train[1].rotors[0];

    // the motor sits at the origin, so turning b's position by 60° gives the third corner
    let c_at = Vec2::from_angle(60f32.to_radians()).rotate(b_at);
    let c_rotor = RotorProps {
        angle: meshed_angle(b_at, b_rotor.angle, b_rotor.teeth, c_at, 8),
        ..plain(8)[0]
    };
    train.push(Placement {
        at: c_at,
        rotors: vec![c_rotor],
    });
    gears(train)
}

/// 6. Compound gear: a motor on layer 1 turns the small top rotor, the large bottom rotor is
///    locked to it, and the bottom rotor drives a small gear on layer 0 at 4x the motor's speed.
fn compound_step_up() -> Vec<ExampleGear> {
    let links = [then(1, 0, compound(16, 8)), then(0, 14, plain(6))];
    gears(place_train(Vec2::ZERO, motor_on(1, 12, 1.0), &links))
}

/// 7. Two motors on one axle, turning opposite ways, each with a follower on its own layer.
fn two_motors_on_one_axle() -> Vec<ExampleGear> {
    let axle = twin_motors((12, 1.0), (8, -1.0));
    let mut train = place_train(Vec2::ZERO, axle.clone(), &[then(0, 7, plain(6))]);
    let top_branch = place_train(Vec2::ZERO, axle, &[then(1, 0, plain_on(1, 10))]);
    train.extend(top_branch.into_iter().skip(1));
    gears(train)
}

/// 8. Layers do not mesh: both 8-tooth gears sit at the meshing distance from the motor, but
///    only the one on layer 0 turns. The one moved to layer 1 stands still.
fn layers_do_not_mesh() -> Vec<ExampleGear> {
    let mut train = place_train(Vec2::ZERO, motor(12, 1.0), &[then(0, 0, plain(8))]);
    let mut on_another_layer =
        place_train(Vec2::ZERO, motor(12, 1.0), &[then(0, 6, plain(8))]).remove(1);
    on_another_layer.rotors[0].layer = 1;
    on_another_layer.rotors = painted(on_another_layer.rotors, &[GHOST_COLOR]);
    train.push(on_another_layer);
    gears(train)
}

// --- row 3: locks ---

/// 9. Clutch: the compound gear of example 6, but its two rotors start free of each other, so
///    the gear on layer 0 stands still. Press L to lock them, and again to let go.
fn clutch_on_l() -> Vec<ExampleGear> {
    let links = [then(1, 0, clutch(16, 8)), then(0, 14, plain(6))];
    let mut train = gears(place_train(Vec2::ZERO, motor_on(1, 12, 1.0), &links));
    train[1].clutch = true;
    train
}

/// 10. Two motors locked together that disagree: the axle jams, and their followers stop too.
fn locked_motors_jam() -> Vec<ExampleGear> {
    let axle = fighting_motors((12, 1.0), (8, -1.0));
    let mut train = place_train(Vec2::ZERO, axle.clone(), &[then(0, 7, plain(6))]);
    let top_branch = place_train(Vec2::ZERO, axle, &[then(1, 0, plain_on(1, 10))]);
    train.extend(top_branch.into_iter().skip(1));
    gears(train)
}

/// 11. Tower: the motor turns the large bottom rotor; the middle rotor is locked to it and drives
///     a gear on layer 1; the small top rotor is free, so its gear on layer 2 stands still.
fn tower_with_a_free_top() -> Vec<ExampleGear> {
    let links = [then(0, 1, tower(14, 10, 8)), then(1, 3, plain_on(1, 6))];
    let mut train = place_train(Vec2::ZERO, motor(12, 1.0), &links);

    let tower_gear = train[1].clone();
    let top_branch = place_train(
        tower_gear.at,
        tower_gear.rotors,
        &[then(2, 7, plain_on(2, 6))],
    );
    train.extend(top_branch.into_iter().skip(1));
    gears(train)
}

/// 12. One motor, two layers: the top rotor is locked to the motor's rotor, so both of their
///     followers turn, on their own layers.
fn one_motor_two_layers() -> Vec<ExampleGear> {
    let axle = compound_motor(12, 8, 1.0);
    let mut train = place_train(Vec2::ZERO, axle.clone(), &[then(0, 7, plain(6))]);
    let top_branch = place_train(Vec2::ZERO, axle, &[then(1, 0, plain_on(1, 10))]);
    train.extend(top_branch.into_iter().skip(1));
    gears(train)
}

/// Press L: each clutch gear locks its top rotor to its bottom rotor, or lets go again.
fn toggle_clutches(
    clutches: Query<&Children, With<ClutchDemo>>,
    rotors: Query<Option<&LockedTo>, With<Rotor>>,
    mut commands: Commands,
) {
    for children in &clutches {
        let gear_rotors: Vec<Entity> = children
            .iter()
            .filter(|&child| rotors.contains(child))
            .collect();
        let [bottom, top] = gear_rotors[..] else {
            continue;
        };

        if let Ok(Some(_)) = rotors.get(top) {
            commands.entity(top).remove::<LockedTo>();
        } else {
            commands.entity(top).insert(LockedTo(bottom));
        }
    }
}

#[cfg(test)]
mod tests {
    use bevy::{asset::AssetPlugin, scene::ScenePlugin};

    use super::*;

    /// Spawning the grid runs every example's `place_train` link checks and every gear's layer
    /// checks, so a broken example fails here and not when the game starts.
    #[test]
    fn the_examples_grid_spawns() {
        let mut app = App::new();
        app.add_plugins((
            TaskPoolPlugin::default(),
            AssetPlugin::default(),
            ScenePlugin,
        ))
        // `asset_value(...)` in the gear scene puts meshes and materials in `Assets<T>`.
        .init_asset::<Mesh>()
        .init_asset::<ColorMaterial>();
        let world = app.world_mut();

        world.spawn_scene(examples_testing()).unwrap();
        world.flush();

        let gear_count = world.query::<&Gear>().iter(world).count();
        assert_eq!(gear_count, 36, "every gear of the 12 examples");
        let lock_count = world.query::<&LockedTo>().iter(world).count();
        assert_eq!(
            lock_count, 4,
            "examples 6, 10, 11 and 12 lock one rotor each; the clutch of 9 starts free"
        );
    }
}
