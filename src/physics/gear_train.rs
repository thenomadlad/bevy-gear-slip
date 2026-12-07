use std::collections::HashSet;

use avian2d::dynamics::rigid_body::AngularVelocity;
use bevy::prelude::*;
use petgraph::{algo::tarjan_scc, graphmap::UnGraphMap};

const GEAR_MESHING_TOLERANCE: f32 = 0.1;

use crate::{
    graphics::gear::{Gear, Rotor, meshing_distance},
    physics::PhysicsSet,
};

#[derive(Component, Default, Clone, Debug)]
pub(crate) struct Driver;

/// Every rotor is a node, and every meshed pair is an edge.
#[derive(Resource, Default)]
struct RotorGraph {
    graph: UnGraphMap<Entity, ()>,
}

impl RotorGraph {
    fn add_link(&mut self, a: Entity, b: Entity) {
        self.graph.add_edge(a, b, ());
    }

    /// One subgraph per group of rotors that are connected through meshes.
    /// A rotor that meshes with nothing is a group of its own.
    fn partitions(&self) -> Vec<UnGraphMap<Entity, ()>> {
        // In an undirected graph, the strongly connected components are the connected components.
        tarjan_scc(&self.graph)
            .into_iter()
            .map(|nodes| {
                let mut part = UnGraphMap::new();
                for &node in &nodes {
                    part.add_node(node);
                    for neighbor in self.graph.neighbors(node) {
                        part.add_edge(node, neighbor, ());
                    }
                }
                part
            })
            .collect()
    }
}

#[derive(Resource, Default)]
struct GraphDirty(bool);

pub(super) fn plugin(app: &mut App) {
    app.init_resource::<RotorGraph>()
        .init_resource::<GraphDirty>()
        .add_observer(detect_gear_delete)
        .add_systems(
            FixedUpdate,
            (
                detect_gear_change.run_if(any_match_filter::<(With<Gear>, Changed<Transform>)>),
                // update rotors' movements if any gear changed
                (
                    rebuild_rotor_graph,
                    zero_out_non_driver_velocities,
                    update_velocities,
                    mark_graph_clean,
                )
                    .chain()
                    .run_if(|dirty: Res<GraphDirty>| dirty.0)
                    .in_set(PhysicsSet),
            ),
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
    rotors: Query<(Entity, &Rotor, &GlobalTransform)>,
    mut graph: ResMut<RotorGraph>,
) {
    graph.graph.clear();

    for (rotor, _, _) in &rotors {
        graph.graph.add_node(rotor);
    }

    for [(a, rotor_a, xf_a), (b, rotor_b, xf_b)] in rotors.iter_combinations() {
        let d = xf_a.translation().xy().distance(xf_b.translation().xy());
        let meshing_distance = meshing_distance(rotor_a.teeth, rotor_b.teeth);
        if f32::abs(d - meshing_distance) <= GEAR_MESHING_TOLERANCE {
            graph.add_link(a, b);
        }
    }
}

fn zero_out_non_driver_velocities(
    all_rotors: Query<&mut AngularVelocity, (With<Rotor>, Without<Driver>)>,
) {
    for mut angular_velocity in all_rotors {
        angular_velocity.0 = 0.0;
    }
}

fn update_velocities(
    drivers: Query<
        (
            Entity,
            &Rotor,
            &GlobalTransform,
            &Transform,
            &AngularVelocity,
        ),
        With<Driver>,
    >,
    mut driven: Query<
        (
            &Rotor,
            &GlobalTransform,
            &mut Transform,
            &mut AngularVelocity,
        ),
        Without<Driver>,
    >,
    rotor_graph: Res<RotorGraph>,
) {
    // DFS to find the new velocities
    let mut visited = HashSet::<Entity>::default();
    for (driver, driver_rotor, driver_xf, driver_transform, driver_omega) in &drivers {
        visited.insert(driver);
        let mut stack = vec![(
            0,
            driver,
            driver_xf.translation().xy(),
            z_angle(driver_transform),
            driver_rotor.teeth,
        )];

        while let Some((depth, current, pos, angle, teeth)) = stack.pop() {
            for next in rotor_graph.graph.neighbors(current) {
                if !visited.insert(next) {
                    // this shouldn't be happening either
                    eprintln!("Cycle detected from: {driver}");
                    continue;
                }

                // Another driver: let it be
                let Ok((rotor, xf, mut transform, mut omega)) = driven.get_mut(next) else {
                    continue;
                };

                let next_pos = xf.translation().xy();
                let next_angle = meshed_angle(pos, angle, teeth, next_pos, rotor.teeth);
                transform.rotation = Quat::from_rotation_z(next_angle);

                let depth = depth + 1;
                omega.0 = driver_omega.0 * driver_rotor.teeth as f32 / rotor.teeth as f32
                    * f32::powi(-1.0, depth);

                stack.push((depth, next, next_pos, next_angle, rotor.teeth));
            }
        }
    }
}

fn z_angle(transform: &Transform) -> f32 {
    transform.rotation.to_euler(EulerRot::XYZ).2
}

fn meshed_angle(a_pos: Vec2, a_angle: f32, a_teeth: usize, b_pos: Vec2, b_teeth: usize) -> f32 {
    let phi = (b_pos - a_pos).to_angle();
    let phase_a = (a_teeth as f32 * (phi - a_angle) / std::f32::consts::TAU).rem_euclid(1.0);
    (phi + std::f32::consts::PI - std::f32::consts::TAU * (0.5 - phase_a) / b_teeth as f32)
        .rem_euclid(std::f32::consts::TAU)
}

#[cfg(test)]
mod tests {
    use std::f32::consts::{PI, TAU};

    use bevy::ecs::system::RunSystemOnce;

    use super::*;

    /// Checks that B has a gap exactly where A has a tooth, at the point where the gears touch.
    ///
    /// Each offset is the angle from that gear's tooth 0 to the contact point, divided by the
    /// angle of one tooth, so both are in teeth. A is measured anticlockwise and B clockwise:
    /// at the contact point, those two directions are the same. The fractional part of the
    /// difference is 0 when two teeth collide head-on, and 0.5 when a tooth sits in a gap.
    fn assert_meshed(
        a_pos: Vec2,
        a_angle: f32,
        a_teeth: usize,
        b_pos: Vec2,
        b_angle: f32,
        b_teeth: usize,
    ) {
        let angle_a_to_b = (b_pos - a_pos).to_angle();
        let angle_b_to_a = angle_a_to_b + PI;
        let single_tooth_angle_a = TAU / a_teeth as f32;
        let single_tooth_angle_b = TAU / b_teeth as f32;

        // angle from each gear's tooth 0 to the contact point, in teeth
        let a_offset = (angle_a_to_b - a_angle) / single_tooth_angle_a;
        let b_offset = (b_angle - angle_b_to_a) / single_tooth_angle_b; // flipped: B is clockwise

        let gap = (a_offset - b_offset).rem_euclid(1.0);
        assert!(
            (gap - 0.5).abs() < 1e-3,
            "Offset is not correct - we are off by {gap} teeth (expected 0.5), a_offset={a_offset} b_offset={b_offset}"
        );
    }

    /// The real plugin, with no Time or TransformPlugin: tests drive FixedUpdate by hand.
    fn app() -> App {
        let mut app = App::new();
        app.add_plugins(plugin);
        app
    }

    /// Runs the FixedUpdate schedule once
    fn fixed_tick(app: &mut App) {
        app.world_mut().run_schedule(FixedUpdate);
    }

    /// A bare rotor: no scene, with a hand-set GlobalTransform in place of propagation.
    fn spawn_rotor(world: &mut World, teeth: usize, at: Vec2, velocity: Option<f32>) -> Entity {
        let mut rotor = world.spawn((
            Rotor { teeth },
            Transform::default(),
            GlobalTransform::from_translation(at.extend(0.0)),
        ));
        if let Some(v) = velocity {
            rotor.insert((Driver, AngularVelocity(v)));
        }
        rotor.id()
    }

    /// Bare rotors have no `Gear`, so nothing sets the flag for us.
    fn solve(app: &mut App) {
        app.world_mut().resource_mut::<GraphDirty>().0 = true;
        fixed_tick(app);
    }

    fn omega(world: &World, rotor: Entity) -> f32 {
        world.get::<AngularVelocity>(rotor).unwrap().0
    }

    fn angle(world: &World, rotor: Entity) -> f32 {
        z_angle(world.get::<Transform>(rotor).unwrap())
    }

    // --- pure functions ---

    #[test]
    fn meshed_angle_puts_a_gap_opposite_a_tooth() {
        let a = Vec2::ZERO;
        for (direction, a_angle, a_teeth, b_teeth) in [
            (0.0, 0.0, 12, 6),
            (45.0, 0.3, 12, 8),
            (-60.0, 2.0, 7, 9),
            (180.0, -1.0, 10, 10),
        ] {
            let b =
                Vec2::from_angle(f32::to_radians(direction)) * meshing_distance(a_teeth, b_teeth);
            let b_angle = meshed_angle(a, a_angle, a_teeth, b, b_teeth);
            assert_meshed(a, a_angle, a_teeth, b, b_angle, b_teeth);
        }
    }

    #[test]
    fn meshed_angle_stays_meshed_under_ratio_rotation() {
        let (a, b) = (Vec2::ZERO, Vec2::new(meshing_distance(12, 6), 0.0));
        let b_angle = meshed_angle(a, 0.3, 12, b, 6);
        // A turns by δ, so B turns by −δ·12/6.
        for delta in [0.1, 1.0, 5.0] {
            assert_meshed(a, 0.3 + delta, 12, b, b_angle - delta * 2.0, 6);
        }
    }

    #[test]
    fn z_angle_reads_rotation_about_z() {
        assert!(
            (z_angle(&Transform::from_rotation(Quat::from_rotation_z(1.2))) - 1.2).abs() < 1e-5
        );
    }

    // --- systems ---

    #[test]
    fn rebuild_links_meshed_pairs_both_ways() {
        let mut app = app();
        let world = app.world_mut();
        let a = spawn_rotor(world, 12, Vec2::ZERO, None);
        let b = spawn_rotor(world, 6, Vec2::X * meshing_distance(12, 6), None);

        world.run_system_once(rebuild_rotor_graph).unwrap();

        let graph = &world.resource::<RotorGraph>().graph;
        assert_eq!(graph.neighbors(a).collect::<Vec<_>>(), vec![b]);
        assert_eq!(graph.neighbors(b).collect::<Vec<_>>(), vec![a]);
    }

    #[test]
    fn rebuild_ignores_gears_outside_tolerance() {
        let mut app = app();
        let world = app.world_mut();
        spawn_rotor(world, 12, Vec2::ZERO, None);
        spawn_rotor(world, 6, Vec2::X * (meshing_distance(12, 6) + 1.0), None);

        world.run_system_once(rebuild_rotor_graph).unwrap();

        assert_eq!(world.resource::<RotorGraph>().graph.edge_count(), 0);
    }

    #[test]
    fn rebuild_drops_stale_links() {
        let mut app = app();
        let world = app.world_mut();
        let a = spawn_rotor(world, 12, Vec2::ZERO, None);
        let b = spawn_rotor(world, 6, Vec2::X * meshing_distance(12, 6), None);
        world.run_system_once(rebuild_rotor_graph).unwrap();

        *world.get_mut::<GlobalTransform>(b).unwrap() = GlobalTransform::from_xyz(5000.0, 0.0, 0.0);
        world.run_system_once(rebuild_rotor_graph).unwrap();

        assert!(!world.resource::<RotorGraph>().graph.contains_edge(a, b));
    }

    #[test]
    fn partitions_split_unconnected_trains() {
        let mut app = app();
        let world = app.world_mut();
        let step = meshing_distance(10, 6);
        let a = spawn_rotor(world, 10, Vec2::ZERO, None);
        let b = spawn_rotor(world, 6, Vec2::X * step, None);
        let c = spawn_rotor(world, 10, Vec2::X * 2.0 * step, None);
        let d = spawn_rotor(world, 8, Vec2::new(0.0, 5000.0), None);
        let e = spawn_rotor(world, 8, Vec2::new(meshing_distance(8, 8), 5000.0), None);
        let lone = spawn_rotor(world, 6, Vec2::new(0.0, -5000.0), None);

        world.run_system_once(rebuild_rotor_graph).unwrap();

        let mut parts: Vec<Vec<Entity>> = world
            .resource::<RotorGraph>()
            .partitions()
            .iter()
            .map(|part| {
                let mut nodes: Vec<_> = part.nodes().collect();
                nodes.sort();
                nodes
            })
            .collect();
        parts.sort();

        let mut expected = vec![vec![a, b, c], vec![d, e], vec![lone]];
        expected.iter_mut().for_each(|part| part.sort());
        expected.sort();
        assert_eq!(parts, expected);

        let chain = world
            .resource::<RotorGraph>()
            .partitions()
            .into_iter()
            .find(|part| part.contains_node(a))
            .unwrap();
        assert_eq!(
            chain.edge_count(),
            2,
            "a-b and b-c, nothing from other trains"
        );
    }

    #[test]
    fn follower_turns_opposite_at_tooth_ratio() {
        let mut app = app();
        let world = app.world_mut();
        spawn_rotor(world, 12, Vec2::ZERO, Some(1.0));
        let follower = spawn_rotor(world, 6, Vec2::X * meshing_distance(12, 6), None);

        solve(&mut app);

        assert!((omega(app.world(), follower) + 2.0).abs() < 1e-5);
    }

    #[test]
    fn idler_cancels_out_along_a_chain() {
        let mut app = app();
        let world = app.world_mut();
        let step = meshing_distance(10, 6);
        spawn_rotor(world, 10, Vec2::ZERO, Some(-1.0));
        let idler = spawn_rotor(world, 6, Vec2::X * step, None);
        let last = spawn_rotor(world, 10, Vec2::X * 2.0 * step, None);

        solve(&mut app);

        assert!((omega(app.world(), idler) - 10.0 / 6.0).abs() < 1e-5);
        assert!(
            (omega(app.world(), last) + 1.0).abs() < 1e-5,
            "same speed and direction as the driver"
        );
    }

    #[test]
    fn unlinked_followers_stand_still() {
        let mut app = app();
        let world = app.world_mut();
        spawn_rotor(world, 8, Vec2::ZERO, Some(1.0));
        let near_miss = spawn_rotor(world, 8, Vec2::X * (meshing_distance(8, 8) + 40.0), None);
        let lone = spawn_rotor(world, 6, Vec2::new(0.0, 5000.0), None);
        world.get_mut::<AngularVelocity>(lone).unwrap().0 = 3.0; // stale value from before

        solve(&mut app);

        assert_eq!(omega(app.world(), near_miss), 0.0);
        assert_eq!(
            omega(app.world(), lone),
            0.0,
            "zeroed when nothing drives it"
        );
    }

    #[test]
    fn drivers_are_never_overwritten() {
        let mut app = app();
        let world = app.world_mut();
        let a = spawn_rotor(world, 12, Vec2::ZERO, Some(1.0));
        let b = spawn_rotor(world, 6, Vec2::X * meshing_distance(12, 6), Some(5.0));

        solve(&mut app);

        assert_eq!(omega(app.world(), a), 1.0);
        assert_eq!(omega(app.world(), b), 5.0);
    }

    #[test]
    fn followers_snap_into_mesh() {
        let mut app = app();
        let world = app.world_mut();
        let driver_pos = Vec2::ZERO;
        let driver = spawn_rotor(world, 12, driver_pos, Some(1.0));
        world.get_mut::<Transform>(driver).unwrap().rotation = Quat::from_rotation_z(0.4);
        let follower_pos = Vec2::from_angle(f32::to_radians(30.0)) * meshing_distance(12, 8);
        let follower = spawn_rotor(world, 8, follower_pos, None);

        solve(&mut app);

        assert_meshed(
            driver_pos,
            0.4,
            12,
            follower_pos,
            angle(app.world(), follower),
            8,
        );
    }

    // --- plugin flow ---

    #[test]
    fn rebuilds_only_while_dirty() {
        let mut app = app();
        spawn_rotor(app.world_mut(), 12, Vec2::ZERO, Some(1.0));
        let follower = spawn_rotor(app.world_mut(), 6, Vec2::X * meshing_distance(12, 6), None);

        app.world_mut().resource_mut::<GraphDirty>().0 = true;
        fixed_tick(&mut app);
        assert!((omega(app.world(), follower) + 2.0).abs() < 1e-5);
        assert!(
            !app.world().resource::<GraphDirty>().0,
            "flag is cleared after a rebuild"
        );

        // Static graph: a value written by hand survives, because nothing recomputes it.
        app.world_mut()
            .get_mut::<AngularVelocity>(follower)
            .unwrap()
            .0 = 9.0;
        fixed_tick(&mut app);
        assert_eq!(omega(app.world(), follower), 9.0);
    }

    #[test]
    fn removing_a_rotor_marks_the_graph_dirty_and_stops_the_rest() {
        let mut app = app();
        let step = meshing_distance(10, 6);
        spawn_rotor(app.world_mut(), 10, Vec2::ZERO, Some(1.0));
        let idler = spawn_rotor(app.world_mut(), 6, Vec2::X * step, None);
        let last = spawn_rotor(app.world_mut(), 10, Vec2::X * 2.0 * step, None);
        app.world_mut().resource_mut::<GraphDirty>().0 = true;
        fixed_tick(&mut app);
        assert!(omega(app.world(), last) != 0.0);

        app.world_mut().despawn(idler);
        assert!(
            app.world().resource::<GraphDirty>().0,
            "observer sets the flag"
        );

        fixed_tick(&mut app);
        assert_eq!(omega(app.world(), last), 0.0);
    }
}
