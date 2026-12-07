use avian2d::{
    collision::collider::{Collider, CollidingEntities, Sensor},
    dynamics::rigid_body::{AngularVelocity, RigidBody},
};
use std::f32::consts::{PI, TAU};

use bevy::prelude::*;

use crate::physics::gear_train::Driver;

/// Arc length along the body circle taken up by one tooth plus one gap.
pub(crate) const TOOTH_PITCH: f32 = 125.6637;
/// Side of the (square, for now) tooth: half the pitch, so teeth and gaps are equal.
const TOOTH_SIZE: f32 = TOOTH_PITCH / 2.0;
/// Each tooth is a square whose center lies on the circle's perimeter. Only half the length protrudes
pub(crate) const TOOTH_REACH: f32 = TOOTH_SIZE / 2.0;
const HUB_RATIO: f32 = 0.3;

/// Center-to-center distance at which two gears' teeth interlock.
pub(crate) fn meshing_distance(a_teeth: u8, b_teeth: u8) -> f32 {
    body_radius(a_teeth) + body_radius(b_teeth) + TOOTH_REACH
}

/// The angle B must have so that it has a gap exactly where A has a tooth, at the point where
/// the gears touch. This is `assert_meshed` (in `test_support`) solved for B's angle.
pub(crate) fn meshed_angle(
    a_pos: Vec2,
    a_angle: f32,
    a_teeth: u8,
    b_pos: Vec2,
    b_teeth: u8,
) -> f32 {
    let angle_a_to_b = (b_pos - a_pos).to_angle();
    let angle_b_to_a = angle_a_to_b + PI;
    let single_tooth_angle_a = TAU / a_teeth as f32;
    let single_tooth_angle_b = TAU / b_teeth as f32;

    // angle from A's tooth 0 to the contact point, in teeth
    let a_offset = (angle_a_to_b - a_angle) / single_tooth_angle_a;
    // B needs a gap there: half a tooth out of phase with A (B is measured clockwise)
    let b_offset = a_offset - 0.5;

    let b_angle = angle_b_to_a + b_offset * single_tooth_angle_b;
    b_angle.rem_euclid(TAU)
}

#[derive(Default, Clone, Debug)]
pub(crate) struct GearProps {
    pub tooth_count: u8,
    pub body_color: Color,
    pub hub_color: Color,
    pub angular_velocity: f32,
}

#[derive(SceneComponent, Default, Clone, Debug)]
#[scene(GearProps)]
pub(crate) struct Gear;

#[derive(Component, Default, Clone, Debug)]
#[require(AngularVelocity, CollidingEntities, Sensor)]
pub(crate) struct Rotor {
    pub teeth: u8,
}

/// Marks one tooth of a gear. The private field means only this module can construct it.
#[derive(Component, Clone, Debug)]
pub(crate) struct Tooth {
    _index: u8,
    _private: (),
}

/// Calculated from a circumference for the number of teeth of [`TOOTH_PITCH`] length
fn body_radius(tooth_count: u8) -> f32 {
    tooth_count as f32 * TOOTH_PITCH / TAU
}

/// Circle through the flat tips of the teeth.
pub(crate) fn outer_radius(tooth_count: u8) -> f32 {
    body_radius(tooth_count) + TOOTH_REACH
}

impl Gear {
    fn scene(props: GearProps) -> impl Scene {
        let body_radius = body_radius(props.tooth_count);
        let driver_or_none = Some(props.angular_velocity)
            .filter(|v| *v != 0.0)
            .map(|omega| bsn! { Driver { omega } });

        bsn! {
            Gear
            Transform
            Visibility
            Children [
                Rotor { teeth: {props.tooth_count}}
                RigidBody::Kinematic
                Collider::circle({outer_radius(props.tooth_count)})
                Transform
                Visibility
                @{driver_or_none}
                Children [
                    #Body
                    Mesh2d(asset_value(Circle::new(body_radius)))
                    MeshMaterial2d::<ColorMaterial>(asset_value(props.body_color))
                    --
                    { teeth(props.tooth_count, body_radius, props.body_color) }
                ]
                --
                #Hub
                Mesh2d(asset_value(Circle::new(body_radius * HUB_RATIO)))
                MeshMaterial2d::<ColorMaterial>(asset_value(props.hub_color))
                Transform::from_xyz(0.0, 0.0, 0.1)
            ]
        }
    }
}

fn teeth(count: u8, body_radius: f32, color: Color) -> impl SceneList {
    (0..count)
        .map(|index| {
            let angle = index as f32 * (TAU / count as f32);
            let pos = Vec2::from_angle(angle) * body_radius;

            bsn! {
                ~{Tooth { _index: index, _private: () }}
                Mesh2d(asset_value(Rectangle::from_length(TOOTH_SIZE)))
                MeshMaterial2d::<ColorMaterial>(asset_value(color))
                Transform::from_xyz(pos.x, pos.y, 0.0).with_rotation(Quat::from_rotation_z(angle))
            }
        })
        .collect::<Vec<_>>()
}

/// Helpers for tests, here and in other modules, that look inside a real gear.
#[cfg(test)]
pub(crate) mod test_support {
    use std::f32::consts::{PI, TAU};

    use super::*;

    /// Spawns a real gear, the same way as the scenes in lib.rs, and returns the `Gear` entity.
    /// A non-zero `omega` makes it a driver.
    pub(crate) fn spawn_gear(world: &mut World, teeth: u8, at: Vec2, omega: f32) -> Entity {
        world
            .spawn_scene(bsn! {
                @Gear { @tooth_count: teeth, @angular_velocity: omega }
                Transform::from_xyz(at.x, at.y, 0.0)
            })
            .unwrap()
            .id()
    }

    /// Checks that B has a gap exactly where A has a tooth, at the point where the gears touch.
    ///
    /// Each offset is the angle from that gear's tooth 0 to the contact point, divided by the
    /// angle of one tooth, so both are in teeth. A is measured anticlockwise and B clockwise:
    /// at the contact point, those two directions are the same. The fractional part of the
    /// difference is 0 when two teeth collide head-on, and 0.5 when a tooth sits in a gap.
    #[track_caller]
    pub(crate) fn assert_meshed(
        a_pos: Vec2,
        a_angle: f32,
        a_teeth: u8,
        b_pos: Vec2,
        b_angle: f32,
        b_teeth: u8,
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

    pub(crate) fn children(world: &World, e: Entity) -> Vec<Entity> {
        world
            .get::<Children>(e)
            .map(|c| c.to_vec())
            .unwrap_or_default()
    }

    /// The child of a gear that turns: it has the `Rotor`, the collider, and the teeth.
    pub(crate) fn rotor_of(world: &World, gear: Entity) -> Entity {
        children(world, gear)
            .into_iter()
            .find(|&e| world.get::<Rotor>(e).is_some())
            .expect("gear has a rotor child")
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::TAU;

    use bevy::{asset::AssetPlugin, mesh::VertexAttributeValues, scene::ScenePlugin};

    use super::test_support::{assert_meshed, children, rotor_of, spawn_gear};
    use super::*;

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

    fn app() -> App {
        let mut app = App::new();
        app.add_plugins((
            TaskPoolPlugin::default(),
            AssetPlugin::default(),
            ScenePlugin,
        ))
        // `asset_value(...)` puts the value in an `Assets<T>`, so register both types.
        .init_asset::<Mesh>()
        .init_asset::<ColorMaterial>();
        app
    }

    fn named(world: &World, e: Entity, name: &str) -> bool {
        world.get::<Name>(e).is_some_and(|n| n.as_str() == name)
    }

    /// Farthest vertex from the mesh origin: the radius, for a circle.
    fn mesh_radius(world: &World, e: Entity) -> f32 {
        let handle = &world.get::<Mesh2d>(e).unwrap().0;
        let mesh = world.resource::<Assets<Mesh>>().get(handle).unwrap();

        let Some(VertexAttributeValues::Float32x3(positions)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("mesh has no 3D positions");
        };

        positions
            .iter()
            .map(|p| Vec2::new(p[0], p[1]).length())
            .fold(0.0, f32::max)
    }

    #[test]
    fn ten_tooth_body_is_200px_in_radius() {
        let mut app = app();
        let world = app.world_mut();
        let gear = spawn_gear(world, 10, Vec2::ZERO, 0.0);

        let body = children(world, rotor_of(world, gear))
            .into_iter()
            .find(|&e| named(world, e, "Body"))
            .expect("rotor has a #Body child");

        let r = mesh_radius(world, body);
        assert!((r - 200.0).abs() < 0.1, "body radius {r}");
    }

    #[test]
    fn teeth_sit_on_the_body_circle_facing_out() {
        let mut app = app();
        let world = app.world_mut();
        let gear = spawn_gear(world, 10, Vec2::ZERO, 0.0);

        let teeth: Vec<_> = children(world, rotor_of(world, gear))
            .into_iter()
            .filter(|&e| world.get::<Tooth>(e).is_some())
            .collect();
        assert_eq!(teeth.len(), 10);

        for (i, tooth) in teeth.into_iter().enumerate() {
            let angle = i as f32 * TAU / 10.0;
            let xf = world.get::<Transform>(tooth).unwrap();
            let expected = Vec2::from_angle(angle) * 200.0;
            assert!(
                xf.translation.xy().distance(expected) < 0.1,
                "tooth {i} at {}, expected {expected}",
                xf.translation.xy()
            );
            // Not `angle_between`: its `acos` turns f32 noise near 1.0 into ~1e-3 rad.
            assert!(
                xf.rotation.abs_diff_eq(Quat::from_rotation_z(angle), 1e-5),
                "tooth {i} rotation {:?}",
                xf.rotation
            );
        }
    }

    #[test]
    fn only_a_moving_gear_is_a_driver() {
        let mut app = app();
        let world = app.world_mut();

        let gear = spawn_gear(world, 10, Vec2::ZERO, 1.5);
        let driver = rotor_of(world, gear);
        let maybe_driver_component = world.get::<Driver>(driver);
        assert!(matches!(
            maybe_driver_component,
            Some(Driver { omega: 1.5 })
        ));

        let gear = spawn_gear(world, 10, Vec2::ZERO, 0.0);
        let follower = rotor_of(world, gear);
        assert!(world.get::<Driver>(follower).is_none());
        assert_eq!(world.get::<AngularVelocity>(follower).unwrap().0, 0.0);
    }

    #[test]
    fn hub_is_outside_the_rotor_and_drawn_on_top() {
        let mut app = app();
        let world = app.world_mut();
        let gear = spawn_gear(world, 10, Vec2::ZERO, 0.0);

        let hub = children(world, gear)
            .into_iter()
            .find(|&e| named(world, e, "Hub"))
            .expect("gear has a #Hub child");
        assert!(world.get::<Transform>(hub).unwrap().translation.z > 0.0);
        assert!(
            !children(world, rotor_of(world, gear)).contains(&hub),
            "a hub under the rotor would turn with it"
        );
    }

    #[test]
    fn teeth_determine_radius() {
        let k = rand::random_range(3..6);

        let r_k = body_radius(k);
        let r_2k = body_radius(2 * k);

        assert!(r_2k == r_k * 2.0);
    }

    #[test]
    fn meshing_distance_puts_tooth_tips_on_the_other_body() {
        // Each tooth sticks out TOOTH_SIZE / 2 past its body circle.
        let expected = body_radius(12) + body_radius(6) + TOOTH_SIZE / 2.0;
        assert!((meshing_distance(12, 6) - expected).abs() < 1e-4);
        assert_eq!(meshing_distance(12, 6), meshing_distance(6, 12));
    }
}
