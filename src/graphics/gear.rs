use avian2d::dynamics::rigid_body::{AngularVelocity, RigidBody};
use bevy::prelude::*;

use crate::physics::gear_train::Driver;

/// Arc length along the body circle taken up by one tooth plus one gap.
pub(crate) const TOOTH_PITCH: f32 = 125.6637;
/// Side of the (square, for now) tooth: half the pitch, so teeth and gaps are equal.
const TOOTH_SIZE: f32 = TOOTH_PITCH / 2.0;
const HUB_RATIO: f32 = 0.3;

/// Center-to-center distance at which two gears' teeth interlock.
pub(crate) fn meshing_distance(a_teeth: usize, b_teeth: usize) -> f32 {
    body_radius(a_teeth) + body_radius(b_teeth) + TOOTH_SIZE / 2.0
}

#[derive(Default, Clone, Debug)]
pub(crate) struct GearProps {
    pub tooth_count: usize,
    pub body_color: Color,
    pub hub_color: Color,
    pub angular_velocity: f32,
}

#[derive(SceneComponent, Default, Clone, Debug)]
#[scene(GearProps)]
pub(crate) struct Gear;

#[derive(Component, Default, Clone, Debug)]
#[require(AngularVelocity)]
pub(crate) struct Rotor {
    pub teeth: usize,
}

/// Calculated from a circumference for the number of teeth of [`TOOTH_PITCH`] length
fn body_radius(tooth_count: usize) -> f32 {
    tooth_count as f32 * TOOTH_PITCH / std::f32::consts::TAU
}

impl Gear {
    fn scene(props: GearProps) -> impl Scene {
        let body_radius = body_radius(props.tooth_count);
        let driver_or_none = Some(props.angular_velocity)
            .filter(|v| *v != 0.0)
            .map(|v| bsn! { Driver AngularVelocity(v) });

        bsn! {
            Gear
            Transform
            Visibility
            Children [
                Rotor { teeth: {props.tooth_count}}
                RigidBody::Kinematic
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

fn teeth(count: usize, body_radius: f32, color: Color) -> impl SceneList {
    (0..count)
        .map(|i| {
            let angle = i as f32 * (std::f32::consts::TAU / count as f32);
            let pos = Vec2::from_angle(angle) * body_radius;

            bsn! {
                Mesh2d(asset_value(Rectangle::from_length(TOOTH_SIZE)))
                MeshMaterial2d::<ColorMaterial>(asset_value(color))
                Transform::from_xyz(pos.x, pos.y, 0.0).with_rotation(Quat::from_rotation_z(angle))
            }
        })
        .collect::<Vec<_>>()
}

#[cfg(test)]
mod tests {
    use std::f32::consts::TAU;

    use bevy::{asset::AssetPlugin, mesh::VertexAttributeValues, scene::ScenePlugin};

    use super::*;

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

    fn spawn_gear(world: &mut World, tooth_count: usize, angular_velocity: f32) -> Entity {
        world
            .spawn_scene(bsn! {
                @Gear { @tooth_count: tooth_count, @angular_velocity: angular_velocity }
            })
            .unwrap()
            .id()
    }

    fn children(world: &World, e: Entity) -> Vec<Entity> {
        world
            .get::<Children>(e)
            .map(|c| c.to_vec())
            .unwrap_or_default()
    }

    fn named(world: &World, e: Entity, name: &str) -> bool {
        world.get::<Name>(e).is_some_and(|n| n.as_str() == name)
    }

    fn rotor_of(world: &World, gear: Entity) -> Entity {
        children(world, gear)
            .into_iter()
            .find(|&e| world.get::<Rotor>(e).is_some())
            .expect("gear has a rotor child")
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
        let gear = spawn_gear(world, 10, 0.0);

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
        let gear = spawn_gear(world, 10, 0.0);

        let teeth: Vec<_> = children(world, rotor_of(world, gear))
            .into_iter()
            .filter(|&e| !named(world, e, "Body"))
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

        let gear = spawn_gear(world, 10, 1.5);
        let driver = rotor_of(world, gear);
        assert!(world.get::<Driver>(driver).is_some());
        assert_eq!(world.get::<AngularVelocity>(driver).unwrap().0, 1.5);

        let gear = spawn_gear(world, 10, 0.0);
        let follower = rotor_of(world, gear);
        assert!(world.get::<Driver>(follower).is_none());
        assert_eq!(world.get::<AngularVelocity>(follower).unwrap().0, 0.0);
    }

    #[test]
    fn hub_is_outside_the_rotor_and_drawn_on_top() {
        let mut app = app();
        let world = app.world_mut();
        let gear = spawn_gear(world, 10, 0.0);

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
