//! The demo page: a grid of example gear trains, one for each idea in the gear train, built
//! from the dishes on the `catalog` menu.

use std::collections::HashMap;

use bevy::{
    camera::ScalingMode,
    input::{
        common_conditions::input_just_pressed,
        mouse::{AccumulatedMouseMotion, MouseScrollUnit, MouseWheel},
        touch::Touches,
    },
    prelude::*,
    ui_widgets::Activate,
    window::{PrimaryWindow, WindowResized},
};

use crate::graphics::{
    catalog::{
        FREE_COLOR, clutch, compound, compound_motor, fighting_motors, motor, motor_on, painted,
        plain, plain_on, then, tower, twin_motors,
    },
    gear::{Gear, LockedTo, Placement, Rotor, RotorProps, meshed_angle, outer_radius, place_train},
};

use super::{
    Screen,
    ui::{ButtonAction, hint, toolbar, toolbar_button},
};

pub(super) fn plugin(app: &mut App) {
    app.init_resource::<DemoLayout>()
        .add_observer(press_clutch_button)
        .add_systems(
            OnEnter(Screen::Demo),
            (spawn_grid, page_toolbar.spawn(), page_hint.spawn()),
        )
        .add_systems(
            Update,
            (
                toggle_clutches.run_if(input_just_pressed(KeyCode::KeyL)),
                lay_out_again_for_a_new_window_size,
                pan_the_grid,
            )
                .run_if(in_state(Screen::Demo)),
        );
}

fn page_toolbar() -> impl Scene {
    bsn! {
        @{toolbar(Screen::Demo)}
        Children [
            @{toolbar_button("Menu", ButtonAction::GoTo(Screen::Menu))}
            --
            @{toolbar_button("Clutch", ClutchButton)}
        ]
    }
}

fn page_hint() -> impl Scene {
    hint(
        Screen::Demo,
        "Drag or scroll to see more. Clutch or L: lock or free example 9.",
    )
}

/// Marks the toolbar button that does what L does: lock or free the clutch.
#[derive(Component, Clone, Default)]
struct ClutchButton;

fn press_clutch_button(
    activate: On<Activate>,
    clutch_buttons: Query<(), With<ClutchButton>>,
    mut commands: Commands,
) {
    if clutch_buttons.contains(activate.entity) {
        commands.run_system_cached(toggle_clutches);
    }
}

// --- the layout: wrap the examples like a flex row, then pan through them ---

/// The size of one cell of the examples grid: big enough for the largest example.
const CELL: Vec2 = Vec2::new(1300.0, 1100.0);
/// Room around the grid, in world units: a little at the sides, and above for the toolbar.
const MARGIN: f32 = 150.0;
/// The narrowest an example may be on screen, in logical pixels, before it gets hard to read.
const NARROWEST_CELL_ON_SCREEN: f32 = 300.0;
const MAX_COLUMNS: usize = 4;
const EXAMPLE_COUNT: usize = 12;

/// The columns the grid is laid out in right now.
#[derive(Resource, Default)]
struct DemoLayout {
    columns: usize,
}

/// The root of the examples grid, to despawn when the layout changes.
#[derive(Component, Clone, Default)]
struct DemoGrid;

/// As many columns as fit with each example at least `NARROWEST_CELL_ON_SCREEN` wide: one on a
/// phone held upright, four on a desktop.
fn columns_for(window_width: f32) -> usize {
    let fitting_columns = (window_width / NARROWEST_CELL_ON_SCREEN).floor() as usize;
    fitting_columns.clamp(1, MAX_COLUMNS)
}

/// The center of example `index`'s cell: left to right, then the next row down, like a
/// wrapping flex row. The first row's centers are at y = 0.
fn cell_center(index: usize, columns: usize) -> Vec2 {
    let column = index % columns;
    let row = index / columns;
    let middle_column = (columns as f32 - 1.0) / 2.0;
    let x = (column as f32 - middle_column) * CELL.x;
    let y = -(row as f32) * CELL.y;
    Vec2::new(x, y)
}

/// The world width the camera shows: every column, and a margin at each side.
fn view_width(columns: usize) -> f32 {
    columns as f32 * CELL.x + 2.0 * MARGIN
}

/// The camera heights that keep the grid on screen: from the top row at the top of the screen
/// down to the bottom row at the bottom. A grid shorter than the screen is centered.
fn pan_range(columns: usize, view_height: f32) -> (f32, f32) {
    let rows = EXAMPLE_COUNT.div_ceil(columns);
    let grid_top = CELL.y / 2.0 + MARGIN;
    let grid_bottom = CELL.y / 2.0 - rows as f32 * CELL.y - MARGIN;

    let top_row_at_the_top = grid_top - view_height / 2.0;
    let bottom_row_at_the_bottom = grid_bottom + view_height / 2.0;
    if bottom_row_at_the_bottom > top_row_at_the_top {
        let middle = (grid_top + grid_bottom) / 2.0;
        return (middle, middle);
    }
    (bottom_row_at_the_bottom, top_row_at_the_top)
}

/// The world height the camera shows for a window, when it shows `view_width` across.
fn view_height(columns: usize, window: &Window) -> f32 {
    view_width(columns) * window.height() / window.width()
}

fn spawn_grid(
    windows: Query<&Window, With<PrimaryWindow>>,
    mut camera: Query<(&mut Projection, &mut Transform), With<Camera2d>>,
    mut layout: ResMut<DemoLayout>,
    mut commands: Commands,
) {
    // no window, as in tests: the desktop layout
    let window = windows.single().ok();
    let columns = window.map_or(MAX_COLUMNS, |window| columns_for(window.width()));
    layout.columns = columns;

    commands.spawn_scene(bsn! {
        @{examples_grid(columns)}
        DemoGrid
        ~{DespawnOnExit(Screen::Demo)}
    });

    if let (Some(window), Ok((mut projection, mut transform))) = (window, camera.single_mut()) {
        show_whole_columns(&mut projection, columns);
        // start at the top row
        let (_, top_row_at_the_top) = pan_range(columns, view_height(columns, window));
        transform.translation = Vec3::new(0.0, top_row_at_the_top, 0.0);
    }
}

fn show_whole_columns(projection: &mut Projection, columns: usize) {
    if let Projection::Orthographic(orthographic) = projection {
        orthographic.scale = 1.0;
        orthographic.scaling_mode = ScalingMode::FixedHorizontal {
            viewport_width: view_width(columns),
        };
    }
}

/// Lays the grid out again when the window changes shape (a phone turned on its side), so the
/// examples wrap to the new width.
fn lay_out_again_for_a_new_window_size(
    mut resizes: MessageReader<WindowResized>,
    windows: Query<&Window, With<PrimaryWindow>>,
    grids: Query<Entity, With<DemoGrid>>,
    mut camera: Query<(&mut Projection, &mut Transform), With<Camera2d>>,
    mut layout: ResMut<DemoLayout>,
    mut commands: Commands,
) {
    if resizes.read().last().is_none() {
        return;
    }
    let Ok(window) = windows.single() else {
        return;
    };
    let columns = columns_for(window.width());

    if columns != layout.columns {
        for grid in &grids {
            commands.entity(grid).despawn();
        }
        layout.columns = columns;
        commands.spawn_scene(bsn! {
            @{examples_grid(columns)}
            DemoGrid
            ~{DespawnOnExit(Screen::Demo)}
        });
    }

    if let Ok((mut projection, mut transform)) = camera.single_mut() {
        show_whole_columns(&mut projection, columns);
        let (lowest, highest) = pan_range(columns, view_height(columns, window));
        transform.translation.y = transform.translation.y.clamp(lowest, highest);
    }
}

/// How far one line of a mouse wheel scrolls, in logical pixels.
const PIXELS_PER_WHEEL_LINE: f32 = 40.0;

/// Moves the camera up and down the grid: drag with a finger or the mouse, or scroll.
fn pan_the_grid(
    windows: Query<&Window, With<PrimaryWindow>>,
    touches: Res<Touches>,
    mut last_touch_positions: Local<HashMap<u64, Vec2>>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mouse_motion: Res<AccumulatedMouseMotion>,
    mut wheel: MessageReader<MouseWheel>,
    layout: Res<DemoLayout>,
    mut camera: Query<&mut Transform, With<Camera2d>>,
) {
    let (Ok(window), Ok(mut transform)) = (windows.single(), camera.single_mut()) else {
        return;
    };

    // how far the content moves down the screen, in logical pixels
    let mut drag_down = 0.0;

    // `Touch::delta` only changes on a frame that gets a touch event, so a finger held still
    // would repeat its last move every frame. Measure each finger from where it was last frame.
    let mut touch_positions = HashMap::new();
    for touch in touches.iter() {
        let position = touch.position();
        if let Some(last_position) = last_touch_positions.get(&touch.id()) {
            drag_down += position.y - last_position.y;
        }
        touch_positions.insert(touch.id(), position);
    }
    *last_touch_positions = touch_positions;

    if mouse_buttons.pressed(MouseButton::Left) {
        drag_down += mouse_motion.delta.y;
    }
    for scroll in wheel.read() {
        let lines_or_pixels = match scroll.unit {
            MouseScrollUnit::Line => PIXELS_PER_WHEEL_LINE,
            MouseScrollUnit::Pixel => 1.0,
        };
        drag_down += scroll.y * lines_or_pixels;
    }
    if drag_down == 0.0 {
        return;
    }

    // content moving down the screen means the camera moves up the world
    let world_per_pixel = view_width(layout.columns) / window.width();
    let camera_up = drag_down * world_per_pixel;
    let (lowest, highest) = pan_range(layout.columns, view_height(layout.columns, window));
    transform.translation.y = (transform.translation.y + camera_up).clamp(lowest, highest);
}

/// Every rotor from the menu declares its own color by role (see `catalog`). Only the hub is
/// colored per gear: dark on a gear that drives, pale on one that follows, so it stands out
/// against the rotor under it.
const DRIVER_HUB: Color = Color::srgb_u8(0x4A, 0x22, 0x0B); // dark brown
const FOLLOWER_HUB: Color = Color::srgb_u8(0xE6, 0xEF, 0xEC); // pale mint
/// For a gear on a layer where nothing meshes with it: out of the plane, so a ghostly gray.
const GHOST_COLOR: Color = Color::srgb_u8(0x6E, 0x72, 0x78);

/// One gear in the examples. A clutch gear locks and unlocks its top rotor when you press L.
pub(super) struct ExampleGear {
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

pub(super) fn gears(placements: Vec<Placement>) -> Vec<ExampleGear> {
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
    let clutch_or_none = clutch.then_some(bsn! { ClutchDemo });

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
pub(super) fn example_scene(gears: Vec<ExampleGear>) -> impl Scene {
    let gears: Vec<_> = gears.into_iter().map(example_gear).collect();

    bsn! {
        Transform
        Visibility
        Children [ {gears} ]
    }
}

/// The smallest rectangle around every rotor of every gear in a layout.
pub(super) fn bounding_box(gears: &[ExampleGear]) -> Rect {
    let mut lowest = Vec2::INFINITY;
    let mut highest = Vec2::NEG_INFINITY;
    for gear in gears {
        let reach = gear
            .placement
            .rotors
            .iter()
            .map(|rotor| outer_radius(rotor.teeth))
            .fold(0.0, f32::max);
        lowest = lowest.min(gear.placement.at - Vec2::splat(reach));
        highest = highest.max(gear.placement.at + Vec2::splat(reach));
    }
    Rect::from_corners(lowest, highest)
}

/// Moves a layout so that the middle of its bounding box sits at `center`.
pub(super) fn centered_at(center: Vec2, mut gears: Vec<ExampleGear>) -> Vec<ExampleGear> {
    let middle = bounding_box(&gears).center();
    let middle_to_center = center - middle;
    for gear in &mut gears {
        gear.placement.at += middle_to_center;
    }
    gears
}

/// The examples grid in `columns` columns. Each example is built around the origin, then
/// centered in its cell.
fn examples_grid(columns: usize) -> impl Scene {
    let examples: [fn() -> Vec<ExampleGear>; EXAMPLE_COUNT] = [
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
        .flat_map(|(index, example)| centered_at(cell_center(index, columns), example()))
        .collect();
    example_scene(all_gears)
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
    use bevy::{
        asset::AssetPlugin,
        scene::ScenePlugin,
        window::{WindowResized, WindowResolution},
    };

    use super::{
        super::test_support::{activate, app, count, press},
        *,
    };

    // --- the layout ---

    #[test]
    fn a_phone_gets_one_column_and_a_desktop_four() {
        assert_eq!(columns_for(390.0), 1, "a phone held upright");
        assert_eq!(columns_for(700.0), 2, "a phone on its side");
        assert_eq!(columns_for(1000.0), 3, "a tablet");
        assert_eq!(columns_for(1280.0), 4, "a laptop");
        assert_eq!(columns_for(3000.0), 4, "never more than four");
        assert_eq!(columns_for(100.0), 1, "never less than one");
    }

    /// Like a wrapping flex row: left to right, then the next row down.
    #[test]
    fn cells_wrap_to_the_next_row() {
        // one column: every example below the one before
        for index in 1..EXAMPLE_COUNT {
            let above = cell_center(index - 1, 1);
            let this = cell_center(index, 1);
            assert_eq!(this.x, 0.0, "example {index} stays in the one column");
            assert_eq!(above.y - this.y, CELL.y, "example {index} is one row down");
        }

        // four columns: the fifth example starts the second row, under the first
        assert_eq!(cell_center(4, 4).x, cell_center(0, 4).x);
        assert_eq!(cell_center(4, 4).y, cell_center(0, 4).y - CELL.y);
        assert_eq!(
            cell_center(0, 4).x,
            -cell_center(3, 4).x,
            "a row is centered on x = 0"
        );
    }

    #[test]
    fn pan_range_shows_the_top_and_the_bottom_row_and_centers_a_short_grid() {
        let view_height = 2000.0;
        let (lowest, highest) = pan_range(1, view_height);
        let grid_top = CELL.y / 2.0 + MARGIN;
        let grid_bottom = CELL.y / 2.0 - EXAMPLE_COUNT as f32 * CELL.y - MARGIN;
        assert_eq!(
            highest + view_height / 2.0,
            grid_top,
            "at the highest, the top of the screen is the top of the grid"
        );
        assert_eq!(
            lowest - view_height / 2.0,
            grid_bottom,
            "at the lowest, the bottom of the screen is the bottom of the grid"
        );

        let (lowest, highest) = pan_range(4, 100_000.0);
        assert_eq!(
            lowest, highest,
            "a grid shorter than the screen does not pan"
        );
    }

    // --- the page ---

    fn spawn_window(app: &mut App, width: u32, height: u32) -> Entity {
        app.world_mut()
            .spawn((
                Window {
                    resolution: WindowResolution::new(width, height),
                    ..default()
                },
                PrimaryWindow,
            ))
            .id()
    }

    #[test]
    fn a_narrow_window_wraps_the_grid_into_one_column_and_a_resize_lays_it_out_again() {
        let mut app = app();
        let window = spawn_window(&mut app, 390, 844);
        press(&mut app, ButtonAction::GoTo(Screen::Demo));
        assert_eq!(app.world().resource::<DemoLayout>().columns, 1);

        app.world_mut()
            .get_mut::<Window>(window)
            .unwrap()
            .resolution = WindowResolution::new(1280, 800);
        app.world_mut().write_message(WindowResized {
            window,
            width: 1280.0,
            height: 800.0,
        });
        app.update();

        assert_eq!(app.world().resource::<DemoLayout>().columns, 4);
        assert_eq!(count::<Gear>(&mut app), 36, "one grid, not two");
    }

    /// A finger that moves 100 px and then holds still moves the grid 100 px, not more: bevy's
    /// `Touch::delta` keeps its last value on frames with no touch event.
    #[test]
    fn a_touch_drag_moves_the_grid_exactly_as_far_as_the_finger() {
        use bevy::input::touch::{TouchInput, TouchPhase, touch_screen_input_system};

        let mut app = app();
        app.add_message::<TouchInput>()
            .add_systems(PreUpdate, touch_screen_input_system);
        let window = spawn_window(&mut app, 390, 844);
        app.world_mut().spawn(Camera2d);
        press(&mut app, ButtonAction::GoTo(Screen::Demo));
        let camera_y = |app: &mut App| {
            let world = app.world_mut();
            world
                .query_filtered::<&Transform, With<Camera2d>>()
                .single(world)
                .unwrap()
                .translation
                .y
        };
        let touch = |phase, y| TouchInput {
            phase,
            position: Vec2::new(100.0, y),
            window,
            force: None,
            id: 7,
        };

        app.world_mut()
            .write_message(touch(TouchPhase::Started, 600.0));
        app.update();
        let before = camera_y(&mut app);

        // the finger moves 100 px up, then holds still for several frames
        app.world_mut()
            .write_message(touch(TouchPhase::Moved, 500.0));
        for _ in 0..6 {
            app.update();
        }
        app.world_mut()
            .write_message(touch(TouchPhase::Ended, 500.0));
        app.update();
        let after = camera_y(&mut app);

        let world_per_pixel = view_width(1) / 390.0;
        let finger_up = 100.0;
        // the content follows the finger up, so the camera moves down the world
        let camera_down = finger_up * world_per_pixel;
        assert!(
            ((before - after) - camera_down).abs() < 0.01,
            "camera moved {} world units, expected {camera_down}",
            before - after
        );
    }

    /// Touch screens have no L key: the Clutch button does the same.
    #[test]
    fn the_clutch_button_locks_and_frees_the_clutch() {
        let mut app = app();
        press(&mut app, ButtonAction::GoTo(Screen::Demo));
        let clutch_button = {
            let world = app.world_mut();
            world
                .query_filtered::<Entity, With<ClutchButton>>()
                .single(world)
                .expect("one clutch button")
        };
        let locks_before = count::<LockedTo>(&mut app);

        activate(&mut app, clutch_button);
        assert_eq!(count::<LockedTo>(&mut app), locks_before + 1, "locked");

        activate(&mut app, clutch_button);
        assert_eq!(count::<LockedTo>(&mut app), locks_before, "free again");
    }

    // --- the examples ---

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

        world.spawn_scene(examples_grid(MAX_COLUMNS)).unwrap();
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
