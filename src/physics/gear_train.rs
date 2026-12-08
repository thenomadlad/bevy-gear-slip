use std::f32::consts::TAU;

use avian2d::{
    collision::collider::{Collider, CollidingEntities},
    dynamics::rigid_body::AngularVelocity,
    physics_transform::{Position, Rotation},
    schedule::PhysicsSystems,
};
use bevy::{platform::collections::HashMap, prelude::*};
use petgraph::{algo::tarjan_scc, graphmap::UnGraphMap};

use crate::graphics::gear::{Gear, LockedTo, Rotor, TOOTH_REACH, meshed_angle};

const GEAR_MESHING_TOLERANCE: f32 = 0.1;

#[derive(Component, Default, Clone, Debug)]
pub(crate) struct Driver {
    pub omega: f32,
}

/// How two rotors in the graph are joined.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Coupling {
    /// Teeth on one layer: the other way, at the same tooth rate.
    Mesh,
    /// One rotor is locked to the other: the same speed and direction, no teeth involved.
    Lock,
}

/// Every rotor is a node, and every mesh or lock between two rotors is an edge.
#[derive(Resource, Default, Deref, DerefMut)]
struct RotorGraph(UnGraphMap<Entity, Coupling>);

impl RotorGraph {
    /// The groups of rotors that are connected through meshes and locks, one list of rotors
    /// per group. A rotor that is joined to nothing is a group of its own.
    fn partitions(&self) -> Vec<Vec<Entity>> {
        // In an undirected graph, the strongly connected components are the connected components.
        tarjan_scc(&self.0)
    }
}

#[derive(Resource, Default)]
struct GraphDirty(bool);

pub(super) fn plugin(app: &mut App) {
    app.init_resource::<RotorGraph>()
        .init_resource::<GraphDirty>()
        .add_observer(detect_gear_delete)
        .add_observer(detect_lock_added)
        .add_observer(detect_lock_removed)
        .add_systems(
            FixedPostUpdate,
            (
                detect_gear_change.run_if(any_match_filter::<(With<Gear>, Changed<Transform>)>),
                // update rotors' movements if any gear changed
                (rebuild_rotor_graph, update_velocities, mark_graph_clean)
                    .chain()
                    .run_if(|dirty: Res<GraphDirty>| dirty.0),
            )
                .chain()
                // After avian's step, `CollidingEntities` and `Rotation` are current.
                // Before its writeback, so avian copies our `Rotation` snaps to `Transform`.
                .after(PhysicsSystems::StepSimulation)
                .before(PhysicsSystems::Writeback),
        );
}

fn detect_gear_delete(_: On<Remove<Rotor>>, mut dirty: ResMut<GraphDirty>) {
    dirty.0 = true;
}

/// Also fires when a lock moves to another rotor: inserting over the old lock replaces it.
fn detect_lock_added(_: On<Insert<LockedTo>>, mut dirty: ResMut<GraphDirty>) {
    dirty.0 = true;
}

/// Also fires when a leader is despawned: bevy removes the lock from each of its followers.
fn detect_lock_removed(_: On<Remove<LockedTo>>, mut dirty: ResMut<GraphDirty>) {
    dirty.0 = true;
}

fn detect_gear_change(mut dirty: ResMut<GraphDirty>) {
    dirty.0 = true;
}

fn mark_graph_clean(mut dirty: ResMut<GraphDirty>) {
    dirty.0 = false;
}

fn rebuild_rotor_graph(
    rotors: Query<(
        Entity,
        &Position,
        &Collider,
        &CollidingEntities,
        Option<&LockedTo>,
    )>,
    mut graph: ResMut<RotorGraph>,
) {
    graph.clear();

    for (a, pos_a, collider_a, touching_a, locked_to) in &rotors {
        graph.add_node(a);

        for &b in touching_a.iter() {
            let Ok((_, pos_b, collider_b, _, _)) = rotors.get(b) else {
                continue;
            };

            // undirected: (a, b) and (b, a) are one edge
            if is_meshed(pos_a.0, collider_a, pos_b.0, collider_b) {
                graph.add_edge(a, b, Coupling::Mesh);
            }
        }

        if let Some(&LockedTo(leader)) = locked_to {
            graph.add_edge(a, leader, Coupling::Lock);
        }
    }
}

fn is_meshed(pos_a: Vec2, collider_a: &Collider, pos_b: Vec2, collider_b: &Collider) -> bool {
    let (Some(ball_a), Some(ball_b)) = (
        collider_a.shape_scaled().as_ball(),
        collider_b.shape_scaled().as_ball(),
    ) else {
        return false;
    };

    let distance_a_to_b = pos_a.distance(pos_b);
    let reach_a_plus_b = ball_a.radius + ball_b.radius;
    let overlap = reach_a_plus_b - distance_a_to_b;

    f32::abs(overlap - TOOTH_REACH) <= GEAR_MESHING_TOLERANCE
}

/// What the solver needs to know about one rotor, copied out of the ECS.
#[derive(Clone, Copy)]
struct RotorState {
    pos: Vec2,
    angle: f32,
    teeth: u8,
    /// `Some` for a driver: the speed it turns at.
    driver_omega: Option<f32>,
}

/// What one rotor gets: a speed, and a snap angle for followers (drivers never snap).
struct RotorPatch {
    omega: f32,
    snap_angle: Option<f32>,
}

fn update_velocities(
    mut rotors_query: Query<(
        Entity,
        &Rotor,
        &Position,
        &mut Rotation,
        &mut AngularVelocity,
        Option<&Driver>,
    )>,
    rotor_graph: Res<RotorGraph>,
) {
    // Copy what the solver reads. `iter()` gives read-only items, even with `&mut` in the query.
    let rotors: HashMap<Entity, RotorState> = rotors_query
        .iter()
        .map(|(entity, rotor, pos, rotation, _, driver)| {
            let state = RotorState {
                pos: pos.0,
                angle: rotation.as_radians(),
                teeth: rotor.teeth,
                driver_omega: driver.map(|driver| driver.omega),
            };
            (entity, state)
        })
        .collect();

    for partition in rotor_graph.partitions() {
        // A jammed train, or one with no driver, stops: every rotor in it gets no patch.
        let patches = solve_partition(&partition, &rotors, &rotor_graph).unwrap_or_default();

        for rotor in partition {
            let Ok((_, _, _, mut rotation, mut omega, _)) = rotors_query.get_mut(rotor) else {
                continue;
            };
            let patch = patches.get(&rotor);

            omega.0 = patch.map_or(0.0, |patch| patch.omega);
            if let Some(snap_angle) = patch.and_then(|patch| patch.snap_angle) {
                *rotation = Rotation::radians(snap_angle);
            }
        }
    }
}

/// Speeds and snap angles for one train, by a walk out from each of its drivers.
/// `None` if two paths disagree on a rotor's speed: the train jams.
fn solve_partition(
    partition: &[Entity],
    rotors: &HashMap<Entity, RotorState>,
    graph: &UnGraphMap<Entity, Coupling>,
) -> Option<HashMap<Entity, RotorPatch>> {
    let mut patches = HashMap::<Entity, RotorPatch>::default();

    for &driver_entity in partition {
        let Some(driver) = rotors.get(&driver_entity) else {
            continue;
        };
        let Some(driver_omega) = driver.driver_omega else {
            continue;
        };
        patches.insert(
            driver_entity,
            RotorPatch {
                omega: driver_omega,
                snap_angle: None,
            },
        );

        // each entry: a rotor, its state after this solve, its speed, and how far this solve
        // turns it (a driver never snaps, so it does not turn)
        let mut stack = vec![(driver_entity, *driver, driver_omega, 0.0)];

        while let Some((current, current_state, current_omega, current_turn)) = stack.pop() {
            for (_, next, &coupling) in graph.edges(current) {
                let Some(&next_state) = rotors.get(&next) else {
                    continue;
                };
                let next_omega = match coupling {
                    Coupling::Mesh => {
                        meshed_omega(current_omega, current_state.teeth, next_state.teeth)
                    }
                    Coupling::Lock => current_omega,
                };

                // Another driver keeps its own speed. Through a mesh, let it be; through a
                // lock, it must turn at this speed too, or the train jams.
                if let Some(other_driver_omega) = next_state.driver_omega {
                    if coupling == Coupling::Lock && !same_speed(other_driver_omega, next_omega) {
                        return None;
                    }
                    continue;
                }

                // Seen already: two paths that disagree jam the whole train.
                if let Some(seen) = patches.get(&next) {
                    if !same_speed(seen.omega, next_omega) {
                        return None;
                    }
                    continue;
                }

                let next_angle = match coupling {
                    // teeth on one layer: snap into mesh, by the smallest turn
                    Coupling::Mesh => nearest_meshed_angle(current_state, next_state),
                    // a lock is rigid: the locked rotor turns as far as its partner did
                    Coupling::Lock => next_state.angle + current_turn,
                };
                let next_turn = next_angle - next_state.angle;
                patches.insert(
                    next,
                    RotorPatch {
                        omega: next_omega,
                        snap_angle: Some(next_angle),
                    },
                );

                // the next rotor walks on from its new angle, not its old one
                let turned_next_state = RotorState {
                    angle: next_angle,
                    ..next_state
                };
                stack.push((next, turned_next_state, next_omega, next_turn));
            }
        }
    }

    Some(patches)
}

/// The speed of a rotor meshed with one that turns at `current_omega`.
fn meshed_omega(current_omega: f32, current_teeth: u8, next_teeth: u8) -> f32 {
    // teeth that pass the contact point per second: the same on both rotors of a mesh
    let single_tooth_angle_current = TAU / current_teeth as f32;
    let current_tooth_rate = current_omega / single_tooth_angle_current;
    // meshed rotors turn opposite ways at the same tooth rate
    let next_tooth_rate = -current_tooth_rate;
    let single_tooth_angle_next = TAU / next_teeth as f32;
    next_tooth_rate * single_tooth_angle_next
}

/// The meshed angle closest to where the next rotor is now. A whole tooth of turn looks the
/// same, so this is the smallest turn that meshes, and rotors locked to it move the least.
fn nearest_meshed_angle(current: RotorState, next: RotorState) -> f32 {
    let meshed = meshed_angle(
        current.pos,
        current.angle,
        current.teeth,
        next.pos,
        next.teeth,
    );
    let single_tooth_angle_next = TAU / next.teeth as f32;

    let turn_to_meshed = meshed - next.angle;
    let whole_teeth = (turn_to_meshed / single_tooth_angle_next).round();
    let smallest_turn = turn_to_meshed - whole_teeth * single_tooth_angle_next;

    next.angle + smallest_turn
}

/// Two speeds agree if they differ by rounding only. Locks multiply and divide by different
/// tooth angles on different paths, so two paths can round differently.
fn same_speed(a: f32, b: f32) -> bool {
    let scale = a.abs().max(b.abs()).max(1.0);
    (a - b).abs() <= 1e-4 * scale
}

#[cfg(test)]
#[expect(
    clippy::neg_multiply,
    reason = "`-1.0 *` is the on-paper direction flip"
)]
mod tests {
    use std::{f32::consts::TAU, time::Duration};

    use bevy::{
        asset::AssetPlugin, ecs::system::RunSystemOnce, scene::ScenePlugin,
        time::TimeUpdateStrategy,
    };

    use crate::graphics::gear::{
        LockedTo, RotorProps, meshing_distance, outer_radius,
        test_support::{
            self, assert_meshed, assert_same_direction, rotor_of, rotor_props, rotors_of,
        },
    };

    use super::*;

    /// Fails with the values on one line. rustaceanvim cuts a panic message at the first
    /// blank line when it makes the inline diagnostic, so keep everything before one.
    /// `#[track_caller]` makes the failure point at the test line, not at this function.
    #[track_caller]
    fn assert_close(actual: f32, expected: f32, what: &str) {
        let error = (actual - expected).abs();
        assert!(
            error <= 1e-5,
            "{what}: expected {expected}, got {actual} (off by {error})"
        );
    }

    // --- pure functions ---

    /// The collider a real gear gets: a circle through the tips of its teeth.
    fn tip_circle(teeth: u8) -> Collider {
        Collider::circle(outer_radius(teeth))
    }

    /// B's center, `distance` away from A at the origin, in the direction `degrees`.
    fn b_at(degrees: f32, distance: f32) -> Vec2 {
        Vec2::from_angle(f32::to_radians(degrees)) * distance
    }

    /// At the meshing distance, two tip circles overlap by exactly one tooth reach, whatever
    /// the sizes and whatever the direction. This ties `outer_radius` and `meshing_distance`
    /// in gear.rs to the overlap rule here.
    #[test]
    fn is_meshed_adjusts_for_overlap() {
        for (a_teeth, b_teeth, degrees) in [
            (12, 6, 0.0),
            (6, 12, 90.0),
            (8, 8, 45.0),
            (7, 9, -60.0),
            (10, 10, 180.0),
        ] {
            let mesh_distance = meshing_distance(a_teeth, b_teeth);
            let b_pos = b_at(degrees, mesh_distance);

            assert!(
                is_meshed(
                    Vec2::ZERO,
                    &tip_circle(a_teeth),
                    b_pos,
                    &tip_circle(b_teeth)
                ),
                "{a_teeth} and {b_teeth} teeth at {degrees}° must mesh"
            );
        }
    }

    #[test]
    fn is_meshed_accepts_a_small_error_either_way() {
        let mesh_distance = meshing_distance(12, 6);
        let small_error = GEAR_MESHING_TOLERANCE * 0.9;

        for distance in [mesh_distance - small_error, mesh_distance + small_error] {
            assert!(
                is_meshed(
                    Vec2::ZERO,
                    &tip_circle(12),
                    b_at(0.0, distance),
                    &tip_circle(6)
                ),
                "{distance} is within tolerance of {mesh_distance}"
            );
        }
    }

    #[test]
    fn is_meshed_rejects_an_error_past_the_tolerance_either_way() {
        let mesh_distance = meshing_distance(12, 6);
        let large_error = GEAR_MESHING_TOLERANCE * 1.1;

        for distance in [mesh_distance - large_error, mesh_distance + large_error] {
            assert!(
                !is_meshed(
                    Vec2::ZERO,
                    &tip_circle(12),
                    b_at(0.0, distance),
                    &tip_circle(6)
                ),
                "{distance} is past tolerance of {mesh_distance}"
            );
        }
    }

    /// The circles overlap in all of these, so avian reports them as colliding.
    /// Only the overlap rule keeps them out of the graph.
    #[test]
    fn is_meshed_rejects_colliding_gears_that_do_not_mesh() {
        let mesh_distance = meshing_distance(8, 8);

        for (why, distance) in [
            ("tips barely touch", mesh_distance + 30.0),
            ("teeth dig into the other body", mesh_distance - 20.0),
            ("one gear on top of the other", 0.0),
        ] {
            assert!(
                !is_meshed(
                    Vec2::ZERO,
                    &tip_circle(8),
                    b_at(30.0, distance),
                    &tip_circle(8)
                ),
                "{why} ({distance} px apart) must not mesh"
            );
        }
    }

    #[test]
    fn is_meshed_does_not_care_which_gear_is_a() {
        let a_pos = Vec2::new(-100.0, 40.0);
        let b_pos = a_pos + b_at(-60.0, meshing_distance(7, 9));
        let (a, b) = (tip_circle(7), tip_circle(9));

        assert!(is_meshed(a_pos, &a, b_pos, &b));
        assert!(is_meshed(b_pos, &b, a_pos, &a));
    }

    /// Only circles have one radius to measure an overlap with.
    #[test]
    fn is_meshed_rejects_shapes_that_are_not_circles() {
        let mesh_distance = meshing_distance(12, 6);
        let b_pos = b_at(0.0, mesh_distance);
        let square = Collider::rectangle(2.0 * outer_radius(6), 2.0 * outer_radius(6));

        assert!(!is_meshed(Vec2::ZERO, &tip_circle(12), b_pos, &square));
        assert!(!is_meshed(Vec2::ZERO, &square, b_pos, &tip_circle(12)));
    }

    // --- graph, on bare rotors (no avian, no scene) ---

    /// Only what `rebuild_rotor_graph` needs: the graph resource. No schedule runs.
    fn graph_world() -> World {
        let mut world = World::new();
        world.init_resource::<RotorGraph>();
        world
    }

    /// A bare rotor with only what `rebuild_rotor_graph` reads. `Rotor` requires
    /// `CollidingEntities`, and [`touch_all`] fills it, because no avian runs here.
    fn spawn_rotor(world: &mut World, teeth: u8, at: Vec2) -> Entity {
        world
            .spawn((Rotor { teeth }, Position(at), tip_circle(teeth)))
            .id()
    }

    /// Stands in for avian's broad phase, as loosely as it can: every rotor is near every
    /// other rotor. Then `is_meshed` alone decides which pairs become edges.
    fn touch_all(world: &mut World) {
        let rotors: Vec<Entity> = world
            .query_filtered::<Entity, With<Rotor>>()
            .iter(world)
            .collect();
        for &a in &rotors {
            let mut touching = world.get_mut::<CollidingEntities>(a).unwrap();
            touching.extend(rotors.iter().copied().filter(|&b| b != a));
        }
    }

    fn rebuild(world: &mut World) {
        touch_all(world);
        world.run_system_once(rebuild_rotor_graph).unwrap();
    }

    #[test]
    fn rebuild_links_meshed_pairs_both_ways() {
        let mut world = graph_world();
        let a = spawn_rotor(&mut world, 12, Vec2::ZERO);
        let b = spawn_rotor(&mut world, 6, Vec2::X * meshing_distance(12, 6));

        rebuild(&mut world);

        let graph = world.resource::<RotorGraph>();
        assert_eq!(graph.neighbors(a).collect::<Vec<_>>(), vec![b]);
        assert_eq!(graph.neighbors(b).collect::<Vec<_>>(), vec![a]);
    }

    #[test]
    fn rebuild_ignores_gears_outside_tolerance() {
        let mut world = graph_world();
        spawn_rotor(&mut world, 12, Vec2::ZERO);
        spawn_rotor(&mut world, 6, Vec2::X * (meshing_distance(12, 6) + 1.0));

        rebuild(&mut world);

        assert_eq!(world.resource::<RotorGraph>().edge_count(), 0);
    }

    /// B moves away, but `CollidingEntities` still lists it (a stale broad phase).
    /// The rebuild must check the geometry again and drop the edge.
    #[test]
    fn rebuild_drops_stale_links() {
        let mut world = graph_world();
        let a = spawn_rotor(&mut world, 12, Vec2::ZERO);
        let b = spawn_rotor(&mut world, 6, Vec2::X * meshing_distance(12, 6));
        rebuild(&mut world);
        assert!(world.resource::<RotorGraph>().contains_edge(a, b));

        world.get_mut::<Position>(b).unwrap().0 = Vec2::new(5000.0, 0.0);
        rebuild(&mut world);

        assert!(!world.resource::<RotorGraph>().contains_edge(a, b));
    }

    #[test]
    fn partitions_split_unconnected_trains() {
        let mut world = graph_world();
        let step = meshing_distance(10, 6);
        let a = spawn_rotor(&mut world, 10, Vec2::ZERO);
        let b = spawn_rotor(&mut world, 6, Vec2::X * step);
        let c = spawn_rotor(&mut world, 10, Vec2::X * 2.0 * step);
        let d = spawn_rotor(&mut world, 8, Vec2::new(0.0, 5000.0));
        let e = spawn_rotor(&mut world, 8, Vec2::new(meshing_distance(8, 8), 5000.0));
        let lone = spawn_rotor(&mut world, 6, Vec2::new(0.0, -5000.0));

        rebuild(&mut world);

        let mut parts = world.resource::<RotorGraph>().partitions();
        parts.iter_mut().for_each(|part| part.sort());
        parts.sort();

        let mut expected = vec![vec![a, b, c], vec![d, e], vec![lone]];
        expected.iter_mut().for_each(|part| part.sort());
        expected.sort();
        assert_eq!(parts, expected);
    }

    // --- locks in the graph (no avian, no scene) ---

    /// Only this module's plugin: its resources and observers. No avian, and no schedule
    /// runs, which is enough to see what marks the graph dirty.
    fn plugin_app() -> App {
        let mut app = App::new();
        app.add_plugins(plugin);
        app
    }

    /// Reads the dirty flag and clears it, so the next step starts clean.
    fn take_dirty(world: &mut World) -> bool {
        std::mem::take(&mut world.resource_mut::<GraphDirty>().0)
    }

    /// A lock couples two rotors on one axle with no teeth: the rebuild links them with a
    /// `Lock` edge, beside the `Mesh` edges it finds from the colliders.
    #[test]
    fn rebuild_adds_a_lock_edge_for_each_locked_rotor() {
        let mut world = graph_world();
        let small = spawn_rotor(&mut world, 8, Vec2::ZERO);
        let large = spawn_rotor(&mut world, 16, Vec2::ZERO);
        let meshed_with_small = spawn_rotor(&mut world, 12, Vec2::X * meshing_distance(8, 12));
        world.entity_mut(large).insert(LockedTo(small));

        rebuild(&mut world);

        let graph = world.resource::<RotorGraph>();
        assert_eq!(
            graph.edge_weight(small, large),
            Some(&Coupling::Lock),
            "small and large are locked"
        );
        assert_eq!(
            graph.edge_weight(small, meshed_with_small),
            Some(&Coupling::Mesh),
            "small and the other gear mesh"
        );
        assert_eq!(graph.edge_count(), 2, "one lock and one mesh, nothing else");
    }

    #[test]
    fn rebuild_drops_a_lock_edge_once_the_lock_is_removed() {
        let mut world = graph_world();
        let small = spawn_rotor(&mut world, 8, Vec2::ZERO);
        let large = spawn_rotor(&mut world, 16, Vec2::ZERO);
        world.entity_mut(large).insert(LockedTo(small));
        rebuild(&mut world);
        assert_eq!(
            world.resource::<RotorGraph>().edge_weight(small, large),
            Some(&Coupling::Lock),
            "precondition: locked"
        );

        world.entity_mut(large).remove::<LockedTo>();
        rebuild(&mut world);

        assert_eq!(
            world.resource::<RotorGraph>().edge_weight(small, large),
            None
        );
    }

    #[test]
    fn rebuild_follows_a_lock_moved_to_another_rotor() {
        let mut world = graph_world();
        let a = spawn_rotor(&mut world, 8, Vec2::ZERO);
        let b = spawn_rotor(&mut world, 10, Vec2::ZERO);
        let c = spawn_rotor(&mut world, 16, Vec2::ZERO);
        world.entity_mut(c).insert(LockedTo(a));
        rebuild(&mut world);

        // inserting over the old lock replaces it
        world.entity_mut(c).insert(LockedTo(b));
        rebuild(&mut world);

        let graph = world.resource::<RotorGraph>();
        assert_eq!(
            graph.edge_weight(b, c),
            Some(&Coupling::Lock),
            "c is locked to b"
        );
        assert_eq!(graph.edge_weight(a, c), None, "c is no longer locked to a");
    }

    /// Locks are an input of the graph, like gear positions: every change to one must mark
    /// the graph dirty, or the solver keeps turning the rotors by the old locks.
    #[test]
    fn every_lock_change_marks_the_graph_dirty() {
        let mut app = plugin_app();
        let world = app.world_mut();
        let a = spawn_rotor(world, 8, Vec2::ZERO);
        let b = spawn_rotor(world, 10, Vec2::ZERO);
        let c = spawn_rotor(world, 16, Vec2::ZERO);
        take_dirty(world);

        world.entity_mut(c).insert(LockedTo(a));
        assert!(take_dirty(world), "lock: insert marks the graph dirty");

        world.entity_mut(c).insert(LockedTo(b));
        assert!(take_dirty(world), "re-lock: replace marks the graph dirty");

        world.entity_mut(c).remove::<LockedTo>();
        assert!(take_dirty(world), "unlock: remove marks the graph dirty");

        world.entity_mut(c).insert(LockedTo(a));
        take_dirty(world);
        world.despawn(a);
        assert!(
            take_dirty(world),
            "despawn of a leader marks the graph dirty"
        );
    }

    // --- behavior, on real gears with avian ---

    /// The game's path: real `@Gear` scenes, and the same physics plugin as lib.rs (avian and
    /// the gear train). Time moves by hand, 1/60 s per frame, as in avian's own tests.
    fn game_app() -> App {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            TransformPlugin,
            AssetPlugin::default(),
            ScenePlugin,
            crate::physics::plugin,
        ))
        // `asset_value(...)` in the gear scene puts meshes and materials in `Assets<T>`.
        .init_asset::<Mesh>()
        .init_asset::<ColorMaterial>()
        .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f32(
            1.0 / 60.0,
        )));
        app.finish();
        app
    }

    /// Spawns a real gear, the same way as the scenes in lib.rs, and returns its rotor.
    /// A non-zero `omega` makes it a driver.
    fn spawn_gear(app: &mut App, teeth: u8, at: Vec2, omega: f32) -> Entity {
        let world = app.world_mut();
        let gear = test_support::spawn_gear(world, teeth, at, omega);
        rotor_of(world, gear)
    }

    /// Runs frames until avian has stepped and the train has had time to update.
    /// The first frame has a zero delta, so it runs no fixed step.
    fn settle(app: &mut App) {
        for _ in 0..5 {
            app.update();
        }
    }

    fn omega(world: &World, rotor: Entity) -> f32 {
        world.get::<AngularVelocity>(rotor).unwrap().0
    }

    /// The rotor's angle in avian, which avian copies to the rendered `Transform`.
    fn angle(world: &World, rotor: Entity) -> f32 {
        world.get::<Rotation>(rotor).unwrap().as_radians()
    }

    /// Turns a rotor to `radians` before the first frame, the way a spawn angle would.
    fn set_angle(app: &mut App, rotor: Entity, radians: f32) {
        app.world_mut()
            .get_mut::<Transform>(rotor)
            .unwrap()
            .rotation = Quat::from_rotation_z(radians);
    }

    /// Three 8-tooth gears on an equilateral triangle, so every pair meshes.
    /// The first one is a driver. Returns their rotors: [driver, b, c].
    fn spawn_triangle(app: &mut App) -> [Entity; 3] {
        let side = meshing_distance(8, 8);
        let center_to_corner = side / f32::sqrt(3.0);
        let corner =
            |k: f32| Vec2::from_angle(f32::to_radians(90.0 + 120.0 * k)) * center_to_corner;

        [
            spawn_gear(app, 8, corner(0.0), 1.0),
            spawn_gear(app, 8, corner(1.0), 0.0),
            spawn_gear(app, 8, corner(2.0), 0.0),
        ]
    }

    #[test]
    fn follower_turns_opposite_at_tooth_ratio() {
        let mut app = game_app();
        spawn_gear(&mut app, 12, Vec2::ZERO, 1.0);
        let follower = spawn_gear(&mut app, 6, Vec2::X * meshing_distance(12, 6), 0.0);

        settle(&mut app);

        assert_close(omega(app.world(), follower), -2.0, "follower ω");
    }

    #[test]
    fn idler_cancels_out_along_a_chain() {
        let mut app = game_app();
        let step = meshing_distance(10, 6);
        spawn_gear(&mut app, 10, Vec2::ZERO, -1.0);
        let idler = spawn_gear(&mut app, 6, Vec2::X * step, 0.0);
        let last = spawn_gear(&mut app, 10, Vec2::X * 2.0 * step, 0.0);

        settle(&mut app);

        assert_close(omega(app.world(), idler), 10.0 / 6.0, "idler ω");
        assert_close(
            omega(app.world(), last),
            -1.0,
            "last ω, same speed and direction as the driver",
        );
    }

    #[test]
    fn unlinked_followers_stand_still() {
        let mut app = game_app();
        spawn_gear(&mut app, 8, Vec2::ZERO, 1.0);
        let near_miss = spawn_gear(&mut app, 8, Vec2::X * (meshing_distance(8, 8) + 40.0), 0.0);
        let lone = spawn_gear(&mut app, 6, Vec2::new(0.0, 5000.0), 0.0);
        app.world_mut().get_mut::<AngularVelocity>(lone).unwrap().0 = 3.0; // stale value from before

        settle(&mut app);

        assert_eq!(omega(app.world(), near_miss), 0.0);
        assert_eq!(
            omega(app.world(), lone),
            0.0,
            "zeroed when nothing drives it"
        );
    }

    /// A driver that meshes with nothing is a train of its own, and it must still turn.
    #[test]
    fn lone_driver_keeps_turning() {
        let mut app = game_app();
        let driver = spawn_gear(&mut app, 8, Vec2::ZERO, 1.0);

        settle(&mut app);

        assert_close(omega(app.world(), driver), 1.0, "lone driver ω");
    }

    #[test]
    fn drivers_are_never_overwritten() {
        let mut app = game_app();
        let a = spawn_gear(&mut app, 12, Vec2::ZERO, 1.0);
        let b = spawn_gear(&mut app, 6, Vec2::X * meshing_distance(12, 6), 5.0);

        settle(&mut app);

        assert_eq!(omega(app.world(), a), 1.0);
        assert_eq!(omega(app.world(), b), 5.0);
    }

    /// The driver starts at 0.4 rad. After it settles, both gears have turned, so compare
    /// the angles they have now: a snapped follower stays meshed while both turn.
    #[test]
    fn followers_snap_into_mesh() {
        let mut app = game_app();
        let driver_pos = Vec2::ZERO;
        let driver = spawn_gear(&mut app, 12, driver_pos, 1.0);
        set_angle(&mut app, driver, 0.4);
        let follower_pos = Vec2::from_angle(f32::to_radians(30.0)) * meshing_distance(12, 8);
        let follower = spawn_gear(&mut app, 8, follower_pos, 0.0);

        settle(&mut app);

        assert_meshed(
            driver_pos,
            angle(app.world(), driver),
            12,
            follower_pos,
            angle(app.world(), follower),
            8,
        );
    }

    /// Driver -> first follower -> second follower, 12 / 8 / 10 teeth, with a bend in the
    /// chain. The second follower is too far from the driver to touch it, so its angle can only
    /// come from the first follower's angle: one wrong snap anywhere breaks the second mesh.
    #[test]
    fn second_follower_snaps_into_mesh_through_the_first() {
        let mut app = game_app();

        let driver_pos = Vec2::ZERO;
        let driver_to_first = Vec2::from_angle(f32::to_radians(30.0)) * meshing_distance(12, 8);
        let first_pos = driver_pos + driver_to_first;
        let first_to_second = Vec2::from_angle(f32::to_radians(-45.0)) * meshing_distance(8, 10);
        let second_pos = first_pos + first_to_second;

        let driver = spawn_gear(&mut app, 12, driver_pos, 1.0);
        set_angle(&mut app, driver, 0.4);
        let first = spawn_gear(&mut app, 8, first_pos, 0.0);
        let second = spawn_gear(&mut app, 10, second_pos, 0.0);

        settle(&mut app);

        assert_eq!(
            app.world().resource::<RotorGraph>().edge_count(),
            2,
            "precondition: a chain of two meshes, the driver does not touch the second follower"
        );
        assert_meshed(
            driver_pos,
            angle(app.world(), driver),
            12,
            first_pos,
            angle(app.world(), first),
            8,
        );
        assert_meshed(
            first_pos,
            angle(app.world(), first),
            8,
            second_pos,
            angle(app.world(), second),
            10,
        );
    }

    // --- cycles ---

    /// Three equal gears on a triangle all mesh with each other. Each mesh flips the
    /// direction, so going around the loop flips it three times: the driver would have to
    /// turn both ways at once. The train jams, and nothing turns, not even the driver.
    #[test]
    fn odd_cycle_jams_every_gear_including_the_driver() {
        let mut app = game_app();
        let [driver, b, c] = spawn_triangle(&mut app);

        settle(&mut app);

        assert_eq!(
            app.world().resource::<RotorGraph>().edge_count(),
            3,
            "precondition: every pair on the triangle meshes"
        );
        for (name, rotor) in [("driver", driver), ("b", b), ("c", c)] {
            assert_eq!(omega(app.world(), rotor), 0.0, "{name} must be jammed");
        }
    }

    /// A jammed train must not snap either. Each gear starts at its own angle, none a whole
    /// number of teeth, so any snap would move at least one of them. Nothing turns in a jam,
    /// so every gear must still be at the angle it was spawned with.
    #[test]
    fn odd_cycle_leaves_every_angle_where_it_was() {
        let mut app = game_app();
        let [driver, b, c] = spawn_triangle(&mut app);

        let start_angles = [("driver", driver, 0.4), ("b", b, 0.1), ("c", c, -0.2)];
        for (_, rotor, start_angle) in start_angles {
            set_angle(&mut app, rotor, start_angle);
        }

        settle(&mut app);

        assert_eq!(
            app.world().resource::<RotorGraph>().edge_count(),
            3,
            "precondition: every pair on the triangle meshes"
        );
        for (name, rotor, start_angle) in start_angles {
            assert_close(
                angle(app.world(), rotor),
                start_angle,
                &format!("{name} angle in a jam"),
            );
        }
    }

    /// Four gears on a square, 12 / 6 / 12 / 6 teeth, so every side is a 12-6 mesh and the
    /// diagonals are too far apart to mesh. The loop flips direction four times, so it is
    /// consistent: the last gear hands back to the driver exactly the speed the driver has.
    #[test]
    fn even_cycle_turns_every_gear_and_closes_back_on_the_driver() {
        let mut app = game_app();

        let side = meshing_distance(12, 6);
        let half_side = side / 2.0;

        // Walk around the square: driver, then anticlockwise.
        let loop_teeth: [u8; 4] = [12, 6, 12, 6];
        let loop_corners = [
            Vec2::new(-half_side, -half_side),
            Vec2::new(half_side, -half_side),
            Vec2::new(half_side, half_side),
            Vec2::new(-half_side, half_side),
        ];
        let driver = spawn_gear(&mut app, loop_teeth[0], loop_corners[0], 1.0);
        let rotors = [
            driver,
            spawn_gear(&mut app, loop_teeth[1], loop_corners[1], 0.0),
            spawn_gear(&mut app, loop_teeth[2], loop_corners[2], 0.0),
            spawn_gear(&mut app, loop_teeth[3], loop_corners[3], 0.0),
        ];

        settle(&mut app);

        assert_eq!(
            app.world().resource::<RotorGraph>().edge_count(),
            4,
            "precondition: the four sides mesh, the diagonals do not"
        );
        assert_eq!(
            omega(app.world(), driver),
            1.0,
            "the driver keeps its speed"
        );

        // Every mesh on the loop, including the closing one from the last gear back to the driver.
        for i in 0..4 {
            let j = (i + 1) % 4;

            let omega_a = omega(app.world(), rotors[i]);
            let omega_b = omega(app.world(), rotors[j]);

            // teeth that pass the contact point per second
            let tooth_rate_a = omega_a * loop_teeth[i] as f32 / TAU;
            let tooth_rate_b = omega_b * loop_teeth[j] as f32 / TAU;

            assert!(omega_a != 0.0, "gear {i} must turn");
            // meshed gears turn opposite ways at the same tooth rate
            assert_close(
                tooth_rate_a,
                -tooth_rate_b,
                &format!("mesh {i}->{j} tooth rate (teeth/s)"),
            );
        }
    }

    // --- several rotors on one gear ---

    /// Spawns one gear at `at` with `rotors` on its axle, and returns the rotors in the order
    /// given.
    fn spawn_rotors(app: &mut App, at: Vec2, rotors: Vec<RotorProps>) -> Vec<Entity> {
        let world = app.world_mut();
        let gear = test_support::spawn_gear_with_rotors(world, at, rotors);
        rotors_of(world, gear)
    }

    /// The layer-1 rotor is locked to the layer-0 rotor, so the two are one compound gear:
    /// a driver turns small on layer 0, large turns with it, the same speed and direction,
    /// and large drives a gear of its own on layer 1.
    ///
    ///     driver (12) ─layer 0─ [small (8) ═locked═ large (16)] ─layer 1─ follower (6)
    #[test]
    fn locked_rotors_on_one_gear_turn_in_lock_step() {
        let mut app = game_app();
        let gear_at = Vec2::ZERO;

        let rotors = spawn_rotors(
            &mut app,
            gear_at,
            vec![
                rotor_props(0, 8),
                RotorProps {
                    locked_to: Some(0),
                    ..rotor_props(1, 16)
                },
            ],
        );
        let [small, large] = rotors[..] else {
            panic!("expected 2 rotors on the gear, got {}", rotors.len());
        };
        spawn_gear(
            &mut app,
            12,
            gear_at - Vec2::X * meshing_distance(12, 8),
            1.0,
        );
        let follower_at = gear_at + Vec2::X * meshing_distance(16, 6);
        let [follower] = spawn_rotors(&mut app, follower_at, vec![rotor_props(1, 6)])[..] else {
            panic!("expected 1 rotor");
        };

        settle(&mut app);

        // small meshes with the driver: the other way, at the tooth ratio
        let small_omega = -1.0 * 12.0 / 8.0;
        assert_close(omega(app.world(), small), small_omega, "small ω");
        // large is locked to small: the same speed, the same direction
        assert_close(
            omega(app.world(), large),
            small_omega,
            "large ω, locked to small",
        );
        // the follower meshes with large: the other way, at large's tooth ratio
        let follower_omega = -small_omega * 16.0 / 6.0;
        assert_close(
            omega(app.world(), follower),
            follower_omega,
            "follower of large ω",
        );
    }

    /// Rotors with no lock only share the axle: each turns on its own. Two drivers in
    /// opposite directions on one gear do not jam, and each drives its own follower.
    ///
    ///     follower (6) ─layer 0─ [a (12), ω = +1 | b (8), ω = −1] ─layer 1─ follower (10)
    #[test]
    fn free_rotors_on_one_gear_turn_independently() {
        let mut app = game_app();
        let gear_at = Vec2::ZERO;

        let rotors = spawn_rotors(
            &mut app,
            gear_at,
            vec![
                RotorProps {
                    angular_velocity: 1.0,
                    ..rotor_props(0, 12)
                },
                RotorProps {
                    angular_velocity: -1.0,
                    ..rotor_props(1, 8)
                },
            ],
        );
        let [a, b] = rotors[..] else {
            panic!("expected 2 rotors on the gear, got {}", rotors.len());
        };
        let follower_of_a = spawn_gear(
            &mut app,
            6,
            gear_at - Vec2::X * meshing_distance(12, 6),
            0.0,
        );
        let follower_of_b_at = gear_at + Vec2::X * meshing_distance(8, 10);
        let [follower_of_b] =
            spawn_rotors(&mut app, follower_of_b_at, vec![rotor_props(1, 10)])[..]
        else {
            panic!("expected 1 rotor");
        };

        settle(&mut app);

        assert_close(omega(app.world(), a), 1.0, "rotor a ω, a driver");
        assert_close(
            omega(app.world(), b),
            -1.0,
            "rotor b ω, a driver the other way",
        );
        assert_close(
            omega(app.world(), follower_of_a),
            -1.0 * 12.0 / 6.0,
            "follower of a ω",
        );
        assert_close(
            omega(app.world(), follower_of_b),
            1.0 * 8.0 / 10.0,
            "follower of b ω",
        );
    }

    /// Teeth mesh only on one layer: a layer-1 gear at exactly the meshing distance from a
    /// layer-0 driver touches no teeth, so it does not turn.
    #[test]
    fn gears_on_different_layers_do_not_mesh() {
        let mut app = game_app();
        spawn_gear(&mut app, 12, Vec2::ZERO, 1.0);
        let other_at = Vec2::X * meshing_distance(12, 8);
        let [other] = spawn_rotors(&mut app, other_at, vec![rotor_props(1, 8)])[..] else {
            panic!("expected 1 rotor");
        };

        settle(&mut app);

        assert_eq!(
            app.world().resource::<RotorGraph>().edge_count(),
            0,
            "no mesh between layer 0 and layer 1"
        );
        assert_eq!(
            omega(app.world(), other),
            0.0,
            "the layer-1 gear stands still"
        );
    }

    /// A locked driver keeps its own ω. Two drivers locked together that disagree would
    /// have to turn at two speeds at once, so they jam: both stop.
    #[test]
    fn locked_drivers_with_different_speeds_jam() {
        let mut app = game_app();

        let rotors = spawn_rotors(
            &mut app,
            Vec2::ZERO,
            vec![
                RotorProps {
                    angular_velocity: 1.0,
                    ..rotor_props(0, 12)
                },
                RotorProps {
                    angular_velocity: -1.0,
                    locked_to: Some(0),
                    ..rotor_props(1, 8)
                },
            ],
        );
        let [leader, follower] = rotors[..] else {
            panic!("expected 2 rotors on the gear, got {}", rotors.len());
        };

        settle(&mut app);

        assert_eq!(
            omega(app.world(), leader),
            0.0,
            "the layer-0 driver is jammed"
        );
        assert_eq!(
            omega(app.world(), follower),
            0.0,
            "the layer-1 driver is jammed"
        );
    }

    /// A lock is a relationship you can add and remove while the game runs. Without it, large
    /// is free and nothing drives it; with it, large turns with small; without it again,
    /// large stops.
    ///
    ///     driver (12) ─layer 0─ [small (8) ┄lock?┄ large (16)] ─layer 1─ follower (6)
    #[test]
    fn a_lock_added_and_removed_at_runtime_changes_who_turns() {
        let mut app = game_app();
        let gear_at = Vec2::ZERO;

        let rotors = spawn_rotors(
            &mut app,
            gear_at,
            vec![rotor_props(0, 8), rotor_props(1, 16)],
        );
        let [small, large] = rotors[..] else {
            panic!("expected 2 rotors on the gear, got {}", rotors.len());
        };
        spawn_gear(
            &mut app,
            12,
            gear_at - Vec2::X * meshing_distance(12, 8),
            1.0,
        );
        let follower_at = gear_at + Vec2::X * meshing_distance(16, 6);
        let [follower] = spawn_rotors(&mut app, follower_at, vec![rotor_props(1, 6)])[..] else {
            panic!("expected 1 rotor");
        };
        let small_omega = -1.0 * 12.0 / 8.0;
        let follower_omega = -small_omega * 16.0 / 6.0;

        settle(&mut app);
        assert_close(omega(app.world(), small), small_omega, "small ω");
        assert_eq!(omega(app.world(), large), 0.0, "large ω before the lock");
        assert_eq!(
            omega(app.world(), follower),
            0.0,
            "follower ω before the lock"
        );

        app.world_mut().entity_mut(large).insert(LockedTo(small));
        settle(&mut app);
        assert_close(
            omega(app.world(), large),
            small_omega,
            "large ω with the lock",
        );
        assert_close(
            omega(app.world(), follower),
            follower_omega,
            "follower ω with the lock",
        );

        app.world_mut().entity_mut(large).remove::<LockedTo>();
        settle(&mut app);
        assert_eq!(omega(app.world(), large), 0.0, "large ω after the unlock");
        assert_eq!(
            omega(app.world(), follower),
            0.0,
            "follower ω after the unlock"
        );
    }

    /// Moving a lock to another rotor while the game runs makes the rotor follow its new
    /// leader. Each leader has its own driver on its own layer, so they turn at different
    /// speeds.
    ///
    ///     driver (12, ω 1) ─layer 0─ [a (8)]
    ///                                [b (10)] ─layer 1─ driver (10, ω 2)
    ///                                [c (16)]  locked to a, then to b
    #[test]
    fn a_lock_moved_to_another_rotor_follows_the_new_leader() {
        let mut app = game_app();
        let gear_at = Vec2::ZERO;

        let rotors = spawn_rotors(
            &mut app,
            gear_at,
            vec![
                rotor_props(0, 8),
                rotor_props(1, 10),
                RotorProps {
                    locked_to: Some(0),
                    ..rotor_props(2, 16)
                },
            ],
        );
        let [a, b, c] = rotors[..] else {
            panic!("expected 3 rotors on the gear, got {}", rotors.len());
        };
        spawn_gear(
            &mut app,
            12,
            gear_at - Vec2::X * meshing_distance(12, 8),
            1.0,
        );
        let driver_of_b = RotorProps {
            angular_velocity: 2.0,
            ..rotor_props(1, 10)
        };
        spawn_rotors(
            &mut app,
            gear_at + Vec2::X * meshing_distance(10, 10),
            vec![driver_of_b],
        );
        let a_omega = -1.0 * 12.0 / 8.0;
        let b_omega = -2.0 * 10.0 / 10.0;

        settle(&mut app);
        assert_close(omega(app.world(), c), a_omega, "c ω, locked to a");

        app.world_mut().entity_mut(c).insert(LockedTo(b));
        settle(&mut app);

        assert_close(omega(app.world(), a), a_omega, "a ω does not change");
        assert_close(omega(app.world(), c), b_omega, "c ω, now locked to b");
    }

    /// Locked rotors are rigid. When the driver snaps small into mesh, large turns by the
    /// same amount, so it stays the same angle ahead of small as at spawn. Large's follower
    /// then snaps to where large is now.
    ///
    ///     driver (12) ─layer 0─ [small (8) ═locked═ large (16), 0.3 rad ahead] ─layer 1─ follower (6)
    #[test]
    fn a_snap_turns_every_rotor_locked_to_the_snapped_one() {
        let mut app = game_app();
        let gear_at = Vec2::ZERO;
        let driver_at = gear_at - Vec2::X * meshing_distance(12, 8);
        let follower_at = gear_at + Vec2::X * meshing_distance(16, 6);
        // small must snap to about 2.75 rad to mesh, far from its spawn angle of 0, so a
        // large that does not turn with it would end up far from 0.3 rad ahead
        let large_ahead_of_small = 0.3;

        let driver = spawn_gear(&mut app, 12, driver_at, 1.0);
        let rotors = spawn_rotors(
            &mut app,
            gear_at,
            vec![
                rotor_props(0, 8),
                RotorProps {
                    angle: large_ahead_of_small,
                    locked_to: Some(0),
                    ..rotor_props(1, 16)
                },
            ],
        );
        let [small, large] = rotors[..] else {
            panic!("expected 2 rotors on the gear, got {}", rotors.len());
        };
        let [follower] = spawn_rotors(&mut app, follower_at, vec![rotor_props(1, 6)])[..] else {
            panic!("expected 1 rotor");
        };

        settle(&mut app);

        let world = app.world();
        let small_angle = angle(world, small);
        let large_angle = angle(world, large);
        // small snapped into mesh with the driver
        assert_meshed(driver_at, angle(world, driver), 12, gear_at, small_angle, 8);
        // large turned with small, so it is still 0.3 rad ahead
        assert_same_direction(
            large_angle - small_angle,
            large_ahead_of_small,
            "large stays as far ahead of small as at spawn",
        );
        // the follower meshes with large where large is now
        assert_meshed(
            gear_at,
            large_angle,
            16,
            follower_at,
            angle(world, follower),
            6,
        );
    }

    /// A lock added while the game runs does not snap: locked rotors touch no teeth. It
    /// freezes the angle between the two rotors, and from then on they turn as one.
    #[test]
    fn a_runtime_lock_keeps_the_angle_between_the_rotors() {
        let mut app = game_app();
        let gear_at = Vec2::ZERO;

        let rotors = spawn_rotors(
            &mut app,
            gear_at,
            vec![
                rotor_props(0, 8),
                RotorProps {
                    angle: 0.3,
                    ..rotor_props(1, 16)
                },
            ],
        );
        let [small, large] = rotors[..] else {
            panic!("expected 2 rotors on the gear, got {}", rotors.len());
        };
        spawn_gear(
            &mut app,
            12,
            gear_at - Vec2::X * meshing_distance(12, 8),
            1.0,
        );
        settle(&mut app);

        app.world_mut().entity_mut(large).insert(LockedTo(small));
        settle(&mut app);
        let angle_between_after_lock = angle(app.world(), large) - angle(app.world(), small);

        // both keep turning, as one
        settle(&mut app);
        let angle_between_later = angle(app.world(), large) - angle(app.world(), small);

        assert_close(
            omega(app.world(), large),
            omega(app.world(), small),
            "large ω, locked to small",
        );
        assert_same_direction(
            angle_between_later,
            angle_between_after_lock,
            "the angle between locked rotors does not change",
        );
    }

    // --- plugin flow ---

    #[test]
    fn rebuilds_only_while_dirty() {
        let mut app = game_app();
        spawn_gear(&mut app, 12, Vec2::ZERO, 1.0);
        let follower = spawn_gear(&mut app, 6, Vec2::X * meshing_distance(12, 6), 0.0);

        settle(&mut app);
        assert_close(
            omega(app.world(), follower),
            -2.0,
            "follower ω after a rebuild",
        );
        assert!(
            !app.world().resource::<GraphDirty>().0,
            "flag is cleared after a rebuild"
        );

        // Static graph: a value written by hand survives, because nothing recomputes it.
        app.world_mut()
            .get_mut::<AngularVelocity>(follower)
            .unwrap()
            .0 = 9.0;
        settle(&mut app);
        assert_eq!(omega(app.world(), follower), 9.0);
    }

    /// Despawn the whole idler gear, as the game would, not only its rotor.
    #[test]
    fn removing_a_rotor_marks_the_graph_dirty_and_stops_the_rest() {
        let mut app = game_app();
        let step = meshing_distance(10, 6);
        spawn_gear(&mut app, 10, Vec2::ZERO, 1.0);
        let idler = spawn_gear(&mut app, 6, Vec2::X * step, 0.0);
        let last = spawn_gear(&mut app, 10, Vec2::X * 2.0 * step, 0.0);
        settle(&mut app);
        assert!(omega(app.world(), last) != 0.0);

        let idler_gear = app.world().get::<ChildOf>(idler).unwrap().parent();
        app.world_mut().despawn(idler_gear);
        assert!(
            app.world().resource::<GraphDirty>().0,
            "observer sets the flag"
        );

        settle(&mut app);
        assert_eq!(omega(app.world(), last), 0.0);
    }
}
