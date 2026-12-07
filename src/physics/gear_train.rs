use std::f32::consts::TAU;

use avian2d::{
    collision::collider::{Collider, CollidingEntities},
    dynamics::rigid_body::AngularVelocity,
    physics_transform::{Position, Rotation},
    schedule::PhysicsSystems,
};
use bevy::{platform::collections::HashMap, prelude::*};
use petgraph::{algo::tarjan_scc, graphmap::UnGraphMap};

use crate::graphics::gear::{Gear, Rotor, TOOTH_REACH, meshed_angle};

const GEAR_MESHING_TOLERANCE: f32 = 0.1;

#[derive(Component, Default, Clone, Debug)]
pub(crate) struct Driver {
    pub omega: f32,
}

/// Every rotor is a node, and every meshed pair is an edge.
#[derive(Resource, Default, Deref, DerefMut)]
struct RotorGraph(UnGraphMap<Entity, ()>);

impl RotorGraph {
    /// The groups of rotors that are connected through meshes, one list of rotors per group.
    /// A rotor that meshes with nothing is a group of its own.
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

fn detect_gear_change(mut dirty: ResMut<GraphDirty>) {
    dirty.0 = true;
}

fn mark_graph_clean(mut dirty: ResMut<GraphDirty>) {
    dirty.0 = false;
}

fn rebuild_rotor_graph(
    rotors: Query<(Entity, &Position, &Collider, &CollidingEntities)>,
    mut graph: ResMut<RotorGraph>,
) {
    graph.clear();

    for (a, pos_a, collider_a, touching_a) in &rotors {
        graph.add_node(a);

        for &b in touching_a.iter() {
            let Ok((_, pos_b, collider_b, _)) = rotors.get(b) else {
                continue;
            };

            // undirected: (a, b) and (b, a) are one edge
            if is_meshed(pos_a.0, collider_a, pos_b.0, collider_b) {
                graph.add_edge(a, b, ());
            }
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
/// `None` if two paths disagree on a gear's speed: the train jams.
fn solve_partition(
    partition: &[Entity],
    rotors: &HashMap<Entity, RotorState>,
    graph: &UnGraphMap<Entity, ()>,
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

        // teeth that pass the contact point per second: the same on both gears of a mesh
        let single_tooth_angle_driver = TAU / driver.teeth as f32;
        let driver_tooth_rate = driver_omega / single_tooth_angle_driver;

        let mut stack = vec![(driver_entity, *driver, driver_tooth_rate)];

        while let Some((current, current_state, current_tooth_rate)) = stack.pop() {
            for next in graph.neighbors(current) {
                let Some(&next_state) = rotors.get(&next) else {
                    continue;
                };
                // Another driver: let it be
                if next_state.driver_omega.is_some() {
                    continue;
                }

                // meshed gears turn opposite ways at the same tooth rate
                let next_tooth_rate = -current_tooth_rate;
                let single_tooth_angle_next = TAU / next_state.teeth as f32;
                let next_omega = next_tooth_rate * single_tooth_angle_next;

                // Seen already: two paths that disagree jam the whole train. An exact `!=` is
                // safe: every path gives ±driver_tooth_rate exactly (negation does not round),
                // and then the same multiplication for the same gear.
                if let Some(seen) = patches.get(&next) {
                    if seen.omega != next_omega {
                        return None;
                    }
                    continue;
                }

                let next_angle = meshed_angle(
                    current_state.pos,
                    current_state.angle,
                    current_state.teeth,
                    next_state.pos,
                    next_state.teeth,
                );
                patches.insert(
                    next,
                    RotorPatch {
                        omega: next_omega,
                        snap_angle: Some(next_angle),
                    },
                );

                // the next gear walks on from its snapped angle, not its old one
                let snapped_next_state = RotorState {
                    angle: next_angle,
                    ..next_state
                };
                stack.push((next, snapped_next_state, next_tooth_rate));
            }
        }
    }

    Some(patches)
}

#[cfg(test)]
mod tests {
    use std::{f32::consts::TAU, time::Duration};

    use bevy::{
        asset::AssetPlugin, ecs::system::RunSystemOnce, scene::ScenePlugin,
        time::TimeUpdateStrategy,
    };

    use crate::graphics::gear::{
        meshing_distance, outer_radius,
        test_support::{self, assert_meshed, rotor_of},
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
