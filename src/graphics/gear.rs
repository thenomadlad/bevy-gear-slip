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

/// Where one gear of a train sits, and how far it is turned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Placement {
    pub teeth: u8,
    pub at: Vec2,
    /// The direction of the gear's tooth 0, anticlockwise from +x.
    pub angle: f32,
}

impl Placement {
    fn compute_next_for(&self, link: &Link) -> Placement {
        // tooth sweep angle
        let tooth_sweep_angle = TAU / self.teeth as f32;
        // tooth n of the previous gear, anticlockwise from its tooth 0
        let tooth_n_angle = self.angle + link.after_tooth as f32 * tooth_sweep_angle;
        // the gap clockwise after tooth n: half a tooth back
        let gap_angle = tooth_n_angle - 0.5 * tooth_sweep_angle;

        // the next gear sits out along the gap
        let this_to_next = Vec2::from_angle(gap_angle) * meshing_distance(self.teeth, link.teeth);
        let next_at = self.at + this_to_next;
        // and its tooth 0 points back along the gap, into it
        let next_angle = (gap_angle + PI).rem_euclid(TAU);

        Placement {
            teeth: link.teeth,
            at: next_at,
            angle: next_angle,
        }
    }
}

/// One more gear in a chain. It has `teeth` teeth, and its tooth 0 goes into the gap that
/// comes clockwise after tooth `after_tooth` of the gear before it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Link {
    pub teeth: u8,
    pub after_tooth: u8,
}

/// Lines gears up in one chain, from a driver whose tooth 0 points at 0 rad.
pub(crate) fn place_train(driver_teeth: u8, driver_at: Vec2, links: &[Link]) -> Vec<Placement> {
    let driver = Placement {
        teeth: driver_teeth,
        at: driver_at,
        angle: 0.0,
    };

    let followers = links.iter().scan(driver, |previous, link| {
        *previous = previous.compute_next_for(link);
        Some(*previous)
    });

    std::iter::once(driver).chain(followers).collect()
}

#[derive(Default, Clone, Debug)]
pub(crate) struct GearProps {
    pub tooth_count: u8,
    pub body_color: Color,
    pub hub_color: Color,
    pub angular_velocity: f32,
    /// The direction of the gear's tooth 0 at spawn, anticlockwise from +x.
    pub angle: f32,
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
                // On the rotor, not the `Gear`: the solver writes global angles to the rotor,
                // so a turned parent would add its own angle to every snap.
                Transform::from_rotation({Quat::from_rotation_z(props.angle)})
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

    // --- gear train factory ---

    /// Fails unless two angles point the same way, whatever whole turns lie between them.
    #[track_caller]
    fn assert_same_direction(actual: f32, expected: f32, what: &str) {
        let difference = (actual - expected).rem_euclid(TAU);
        let error = difference.min(TAU - difference);
        assert!(
            error < 1e-4,
            "{what}: expected {expected} rad, got {actual} rad (off by {error} rad, mod TAU)"
        );
    }

    #[track_caller]
    fn assert_same_point(actual: Vec2, expected: Vec2, what: &str) {
        let error = actual.distance(expected);
        assert!(
            error < 1e-3,
            "{what}: expected {expected}, got {actual} (off by {error} px)"
        );
    }

    /// The driver's tooth 0 points at 0 rad: that is "position 0".
    #[test]
    fn train_of_one_is_the_driver_with_tooth_0_at_0_rad() {
        let driver_at = Vec2::new(-30.0, 40.0);

        let train = place_train(12, driver_at, &[]);

        let driver = Placement {
            teeth: 12,
            at: driver_at,
            angle: 0.0,
        };
        assert_eq!(train, vec![driver]);
    }

    /// Teeth count anticlockwise, so the gap clockwise after tooth n is half a tooth back
    /// from it. The second gear sits out along that gap, with its tooth 0 in it.
    #[test]
    fn second_gear_goes_into_the_gap_clockwise_after_tooth_n() {
        let driver_at = Vec2::new(100.0, -50.0);

        // first and last tooth, and two in between
        for after_tooth in [0, 1, 5, 11] {
            let train = place_train(
                12,
                driver_at,
                &[Link {
                    teeth: 8,
                    after_tooth,
                }],
            );
            assert_eq!(train.len(), 2, "the driver and one gear");
            let follower = train[1];

            let single_tooth_angle_driver = TAU / 12.0;
            // tooth n of the driver, whose tooth 0 is at 0 rad
            let tooth_n_angle = after_tooth as f32 * single_tooth_angle_driver;
            // the gap clockwise after tooth n
            let gap_angle = tooth_n_angle - 0.5 * single_tooth_angle_driver;
            let driver_to_follower = Vec2::from_angle(gap_angle) * meshing_distance(12, 8);
            let expected_at = driver_at + driver_to_follower;
            // the follower's tooth 0 points back along the gap, at the driver
            let expected_angle = gap_angle + PI;

            let what = format!("after tooth {after_tooth}");
            assert_eq!(follower.teeth, 8, "{what}: teeth");
            assert_same_point(follower.at, expected_at, &what);
            assert_same_direction(follower.angle, expected_angle, &what);
            assert_meshed(driver_at, 0.0, 12, follower.at, follower.angle, 8);
        }
    }

    /// Each link is relative to the gear before it, so a wrong angle on one gear moves
    /// every gear after it.
    #[test]
    fn every_gear_in_a_chain_goes_into_the_gap_after_its_link_tooth() {
        let links = [
            Link {
                teeth: 8,
                after_tooth: 3,
            },
            Link {
                teeth: 10,
                after_tooth: 0,
            },
            Link {
                teeth: 6,
                after_tooth: 7,
            },
        ];

        let train = place_train(12, Vec2::ZERO, &links);
        assert_eq!(train.len(), 4, "the driver and one gear per link");

        for (k, link) in links.iter().enumerate() {
            let (gear, next) = (train[k], train[k + 1]);
            let what = format!("gear {} on gear {k}", k + 1);
            assert_eq!(next.teeth, link.teeth, "{what}: teeth");

            let distance = gear.at.distance(next.at);
            let expected_distance = meshing_distance(gear.teeth, next.teeth);
            assert!(
                (distance - expected_distance).abs() < 1e-3,
                "{what}: {distance} px apart, expected {expected_distance}"
            );

            // gear k+1 sits out along the gap clockwise after tooth n of gear k
            let single_tooth_angle = TAU / gear.teeth as f32;
            let tooth_n_angle = gear.angle + link.after_tooth as f32 * single_tooth_angle;
            let gap_angle = tooth_n_angle - 0.5 * single_tooth_angle;
            let gear_to_next = (next.at - gear.at).to_angle();
            assert_same_direction(gear_to_next, gap_angle, &format!("{what}: direction"));

            // and its tooth 0 points back at gear k
            let next_to_gear = (gear.at - next.at).to_angle();
            assert_same_direction(next.angle, next_to_gear, &format!("{what}: tooth 0"));

            assert_meshed(
                gear.at, gear.angle, gear.teeth, next.at, next.angle, next.teeth,
            );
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
