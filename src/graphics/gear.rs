use std::{
    collections::HashMap,
    f32::consts::{PI, TAU},
};

use avian2d::{
    collision::collider::{Collider, CollidingEntities, CollisionLayers, Sensor},
    dynamics::rigid_body::{AngularVelocity, RigidBody},
};
use bevy::{prelude::*, scene::Ready};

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

/// One rotor of a gear. A non-zero `angular_velocity` makes it a driver.
#[derive(Default, Clone, Copy, Debug, PartialEq)]
pub(crate) struct RotorProps {
    /// The rotor's z-index on its gear's axle. Teeth only mesh between rotors on the same
    /// layer, and no two rotors of one gear share a layer.
    pub layer: u8,
    pub teeth: u8,
    pub angular_velocity: f32,
    /// The direction of the rotor's tooth 0 at spawn, anticlockwise from +x.
    pub angle: f32,
    /// The layer of another rotor on this gear that this one turns with.
    pub locked_to: Option<u8>,
    /// The rotor's own color, used exactly. `None`: the gear's body color, lighter for each
    /// layer up.
    pub color: Option<Color>,
}

/// Where one gear of a train sits, and its rotors with their placed angles.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Placement {
    pub at: Vec2,
    pub rotors: Vec<RotorProps>,
}

impl Placement {
    fn rotor_on_layer(&self, layer: u8) -> Option<&RotorProps> {
        self.rotors.iter().find(|rotor| rotor.layer == layer)
    }

    fn compute_next_for(&self, link: &Link) -> Placement {
        let layer = link.layer;
        let from = self.rotor_on_layer(layer).unwrap_or_else(|| {
            panic!("a link on layer {layer} needs a rotor on layer {layer} of the gear before it")
        });
        let to = link
            .rotors
            .iter()
            .find(|rotor| rotor.layer == layer)
            .unwrap_or_else(|| {
                panic!("a link on layer {layer} needs a rotor on layer {layer} of its new gear")
            });

        // tooth sweep angle of the rotor this link meshes with
        let tooth_sweep_angle = TAU / from.teeth as f32;
        // tooth n of that rotor, anticlockwise from its tooth 0
        let tooth_n_angle = from.angle + link.after_tooth as f32 * tooth_sweep_angle;
        // the gap clockwise after tooth n: half a tooth back
        let gap_angle = tooth_n_angle - 0.5 * tooth_sweep_angle;

        // the next gear sits out along the gap
        let this_to_next = Vec2::from_angle(gap_angle) * meshing_distance(from.teeth, to.teeth);
        let next_at = self.at + this_to_next;
        // and the tooth 0 of its rotor on this layer points back along the gap, into it
        let next_angle = (gap_angle + PI).rem_euclid(TAU);

        // only the rotor on the link's layer turns to mesh; the others keep their angles
        let rotors = link
            .rotors
            .iter()
            .map(|&rotor| {
                if rotor.layer == layer {
                    RotorProps {
                        angle: next_angle,
                        ..rotor
                    }
                } else {
                    rotor
                }
            })
            .collect();

        Placement {
            at: next_at,
            rotors,
        }
    }
}

/// One more gear in a chain. Its rotor on `layer` meshes with the rotor on `layer` of the
/// gear before: its tooth 0 goes into the gap clockwise after tooth `after_tooth` there.
#[derive(Clone, Debug)]
pub(crate) struct Link {
    pub layer: u8,
    pub after_tooth: u8,
    pub rotors: Vec<RotorProps>,
}

/// Lines gears up in one chain. The first gear's rotors keep the angles they are given.
pub(crate) fn place_train(
    first_at: Vec2,
    first_rotors: Vec<RotorProps>,
    links: &[Link],
) -> Vec<Placement> {
    let first = Placement {
        at: first_at,
        rotors: first_rotors,
    };

    let followers = links.iter().scan(first.clone(), |previous, link| {
        *previous = previous.compute_next_for(link);
        Some(previous.clone())
    });

    std::iter::once(first).chain(followers).collect()
}

#[derive(Default, Clone, Debug)]
pub(crate) struct GearProps {
    /// The rotors on this gear's axle, all at the gear's position. Each one is a child of the
    /// gear, in this order, beside the hub.
    pub rotors: Vec<RotorProps>,
    pub body_color: Color,
    pub hub_color: Color,
}

#[derive(SceneComponent, Default, Clone, Debug)]
#[scene(GearProps)]
pub(crate) struct Gear;

#[derive(Component, Default, Clone, Debug)]
#[require(AngularVelocity, CollidingEntities, Sensor)]
pub(crate) struct Rotor {
    pub teeth: u8,
}

/// A rotor's layer, so the gear can find each rotor by layer once it has spawned.
#[derive(Component, Clone, Copy, Debug)]
struct RotorLayer(u8);

/// A lock that waits for the whole gear to spawn: the layer of the rotor to turn with.
#[derive(Component, Clone, Copy, Debug)]
struct PendingLock(u8);

/// A rotor locked to another turns with it: the same speed and direction. Insert or remove it
/// at any time. It is immutable, so every change is an insert or a remove, which the gear
/// train sees.
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq)]
#[component(immutable)]
#[relationship(relationship_target = LockedFollowers)]
pub(crate) struct LockedTo(pub Entity);

/// The rotors locked to this one. Bevy keeps it up to date from their `LockedTo`.
#[derive(Component, Debug, Default, Deref)]
#[relationship_target(relationship = LockedTo)]
pub(crate) struct LockedFollowers(Vec<Entity>);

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

/// How far apart two layers draw. A higher layer draws above a lower one.
const LAYER_Z_STEP: f32 = 0.01;

fn layer_z(layer: u8) -> f32 {
    layer as f32 * LAYER_Z_STEP
}

/// How much lighter each layer draws than the one below it, so the rings of a stack stand
/// apart even in one base color.
const LAYER_LIGHTENING: f32 = 0.12;

pub(crate) fn layer_color(base: Color, layer: u8) -> Color {
    // layer 0 is the base itself: `lighter(0.0)` converts to another color space and back,
    // which changes the last digits
    if layer == 0 {
        return base;
    }
    base.lighter(layer as f32 * LAYER_LIGHTENING)
}

impl Gear {
    fn scene(props: GearProps) -> impl Scene {
        check_layers(&props.rotors);

        let rotors: Vec<_> = props
            .rotors
            .iter()
            .map(|&rotor_props| rotor(rotor_props, props.body_color))
            .collect();

        // the hub sits on top of every rotor, so size it to the smallest one
        let smallest_body_radius = props
            .rotors
            .iter()
            .map(|rotor_props| body_radius(rotor_props.teeth))
            .fold(f32::INFINITY, f32::min);
        let hub_radius = smallest_body_radius * HUB_RATIO;
        // and draw it above the highest layer of this gear
        let highest_layer = props.rotors.iter().map(|rotor| rotor.layer).max();
        let hub_z = layer_z(highest_layer.unwrap_or(0)) + LAYER_Z_STEP;

        bsn! {
            Gear
            Transform
            Visibility
            on(lock_rotors_by_layer)
            Children [
                { rotors }
                --
                #Hub
                Mesh2d(asset_value(Circle::new(hub_radius)))
                MeshMaterial2d::<ColorMaterial>(asset_value(props.hub_color))
                Transform::from_xyz(0.0, 0.0, hub_z)
            ]
        }
    }
}

/// Each layer holds at most one rotor, and a lock must name a layer that has one.
fn check_layers(rotors: &[RotorProps]) {
    for (index, rotor) in rotors.iter().enumerate() {
        let layer_taken = rotors[..index]
            .iter()
            .any(|earlier| earlier.layer == rotor.layer);
        assert!(
            !layer_taken,
            "two rotors on layer {} of one gear",
            rotor.layer
        );
    }
    for rotor in rotors {
        if let Some(leader_layer) = rotor.locked_to {
            let leader_exists = rotors.iter().any(|other| other.layer == leader_layer);
            assert!(
                leader_exists,
                "the rotor on layer {} is locked to layer {leader_layer}, which has no rotor",
                rotor.layer
            );
        }
    }
}

/// Runs once the whole gear has spawned, so every rotor exists: turns each pending lock, a
/// layer, into `LockedTo` the rotor on that layer.
fn lock_rotors_by_layer(
    ready: On<Ready>,
    children: Query<&Children>,
    rotors: Query<(&RotorLayer, Option<&PendingLock>)>,
    mut commands: Commands,
) {
    let Ok(gear_children) = children.get(ready.entity) else {
        return;
    };
    let gear_children = gear_children.to_vec();

    let rotor_on_layer: HashMap<u8, Entity> = gear_children
        .iter()
        .filter_map(|&child| {
            let (layer, _) = rotors.get(child).ok()?;
            Some((layer.0, child))
        })
        .collect();

    for child in gear_children {
        let Ok((_, Some(&PendingLock(leader_layer)))) = rotors.get(child) else {
            continue;
        };
        // `check_layers` made sure this layer has a rotor
        let leader = rotor_on_layer[&leader_layer];
        commands
            .entity(child)
            .insert(LockedTo(leader))
            .remove::<PendingLock>();
    }
}

/// One rotor on a gear's axle: it turns on its own, with its own body and teeth, drawn at
/// its layer's z, in its own color or else the gear's.
fn rotor(props: RotorProps, body_color: Color) -> impl Scene {
    let body_radius = body_radius(props.teeth);
    let driver_or_none = Some(props.angular_velocity)
        .filter(|v| *v != 0.0)
        .map(|omega| bsn! { Driver { omega } });
    let pending_lock_or_none = props
        .locked_to
        .map(|leader_layer| bsn! { ~{PendingLock(leader_layer)} });
    // teeth only mesh on one layer: the collider is in its layer, and only sees that layer
    let layer_bit = 1u32 << props.layer;
    let z = layer_z(props.layer);
    let color = props
        .color
        .unwrap_or_else(|| layer_color(body_color, props.layer));

    bsn! {
        Rotor { teeth: {props.teeth} }
        ~{RotorLayer(props.layer)}
        RigidBody::Kinematic
        Collider::circle({outer_radius(props.teeth)})
        ~{CollisionLayers::new(layer_bit, layer_bit)}
        // On the rotor, not the `Gear`: the solver writes global angles to the rotor,
        // so a turned parent would add its own angle to every snap.
        Transform::from_xyz(0.0, 0.0, z).with_rotation({Quat::from_rotation_z(props.angle)})
        Visibility
        @{driver_or_none}
        @{pending_lock_or_none}
        Children [
            #Body
            Mesh2d(asset_value(Circle::new(body_radius)))
            MeshMaterial2d::<ColorMaterial>(asset_value(color))
            --
            { teeth(props.teeth, body_radius, color) }
        ]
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

    /// Spawns a real one-rotor gear, the same way as the scenes in lib.rs, and returns the
    /// `Gear` entity. Its one rotor is on layer 0. A non-zero `omega` makes it a driver.
    pub(crate) fn spawn_gear(world: &mut World, teeth: u8, at: Vec2, omega: f32) -> Entity {
        let rotor = RotorProps {
            angular_velocity: omega,
            ..rotor_props(0, teeth)
        };
        spawn_gear_with_rotors(world, at, vec![rotor])
    }

    /// Spawns a real gear with several rotors on one axle, and returns the `Gear` entity.
    /// Each rotor's `layer` is its z-index; its `locked_to` names the layer it turns with.
    pub(crate) fn spawn_gear_with_rotors(
        world: &mut World,
        at: Vec2,
        rotors: Vec<RotorProps>,
    ) -> Entity {
        let gear = world
            .spawn_scene(bsn! {
                @Gear { @rotors: rotors }
                Transform::from_xyz(at.x, at.y, 0.0)
            })
            .unwrap()
            .id();
        // the gear's `Ready` observer sets each `LockedTo` with commands; in a game, the
        // system that spawned the gear applies them when it ends, so do the same here
        world.flush();
        gear
    }

    /// A rotor with only a layer and teeth: a follower at angle 0, locked to nothing.
    pub(crate) fn rotor_props(layer: u8, teeth: u8) -> RotorProps {
        RotorProps {
            layer,
            teeth,
            ..default()
        }
    }

    /// Fails unless two angles point the same way, whatever whole turns lie between them.
    #[track_caller]
    pub(crate) fn assert_same_direction(actual: f32, expected: f32, what: &str) {
        let difference = (actual - expected).rem_euclid(TAU);
        let error = difference.min(TAU - difference);
        assert!(
            error < 1e-4,
            "{what}: expected {expected} rad, got {actual} rad (off by {error} rad, mod TAU)"
        );
    }

    /// The rotors of a gear, in the order the gear was given them.
    pub(crate) fn rotors_of(world: &World, gear: Entity) -> Vec<Entity> {
        children(world, gear)
            .into_iter()
            .filter(|&e| world.get::<Rotor>(e).is_some())
            .collect()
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

    use super::test_support::{
        assert_meshed, assert_same_direction, children, rotor_of, rotor_props, rotors_of,
        spawn_gear, spawn_gear_with_rotors,
    };
    use super::*;
    use avian2d::prelude::CollisionLayers;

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

    #[track_caller]
    fn assert_same_point(actual: Vec2, expected: Vec2, what: &str) {
        let error = actual.distance(expected);
        assert!(
            error < 1e-3,
            "{what}: expected {expected}, got {actual} (off by {error} px)"
        );
    }

    /// The rotor on `layer` of a placed gear.
    #[track_caller]
    fn rotor_on_layer(gear: &Placement, layer: u8) -> &RotorProps {
        gear.rotors
            .iter()
            .find(|rotor| rotor.layer == layer)
            .unwrap_or_else(|| panic!("no rotor on layer {layer} of the gear at {}", gear.at))
    }

    /// A one-rotor gear whose rotor sits on `layer` and meshes with the rotor on the same
    /// layer of the gear before.
    fn one_rotor_link(layer: u8, after_tooth: u8, teeth: u8) -> Link {
        Link {
            layer,
            after_tooth,
            rotors: vec![rotor_props(layer, teeth)],
        }
    }

    #[track_caller]
    fn assert_close_px(actual: f32, expected: f32, what: &str) {
        let error = (actual - expected).abs();
        assert!(
            error < 1e-3,
            "{what}: expected {expected} px, got {actual} px (off by {error})"
        );
    }

    /// The first gear's rotors keep the angles they are given; tooth 0 at 0 rad is
    /// "position 0".
    #[test]
    fn train_of_one_is_the_first_gear_with_tooth_0_at_0_rad() {
        let first_at = Vec2::new(-30.0, 40.0);

        let train = place_train(first_at, vec![rotor_props(0, 12)], &[]);

        let first = Placement {
            at: first_at,
            rotors: vec![rotor_props(0, 12)],
        };
        assert_eq!(train, vec![first]);
    }

    /// Teeth count anticlockwise, so the gap clockwise after tooth n is half a tooth back
    /// from it. The second gear sits out along that gap, with its tooth 0 in it.
    #[test]
    fn second_gear_goes_into_the_gap_clockwise_after_tooth_n() {
        let first_at = Vec2::new(100.0, -50.0);

        // first and last tooth, and two in between
        for after_tooth in [0, 1, 5, 11] {
            let link = one_rotor_link(0, after_tooth, 8);

            let train = place_train(first_at, vec![rotor_props(0, 12)], &[link]);
            assert_eq!(train.len(), 2, "the first gear and one more");
            let follower_gear = &train[1];
            let follower = rotor_on_layer(follower_gear, 0);

            let single_tooth_angle_first = TAU / 12.0;
            // tooth n of the first gear, whose tooth 0 is at 0 rad
            let tooth_n_angle = after_tooth as f32 * single_tooth_angle_first;
            // the gap clockwise after tooth n
            let gap_angle = tooth_n_angle - 0.5 * single_tooth_angle_first;
            let first_to_follower = Vec2::from_angle(gap_angle) * meshing_distance(12, 8);
            let expected_at = first_at + first_to_follower;
            // the follower's tooth 0 points back along the gap, at the first gear
            let expected_angle = gap_angle + PI;

            let what = format!("after tooth {after_tooth}");
            assert_eq!(follower.teeth, 8, "{what}: teeth");
            assert_same_point(follower_gear.at, expected_at, &what);
            assert_same_direction(follower.angle, expected_angle, &what);
            assert_meshed(first_at, 0.0, 12, follower_gear.at, follower.angle, 8);
        }
    }

    /// Each link is relative to the gear before it, so a wrong angle on one gear moves
    /// every gear after it.
    #[test]
    fn every_gear_in_a_chain_goes_into_the_gap_after_its_link_tooth() {
        let links = [
            one_rotor_link(0, 3, 8),
            one_rotor_link(0, 0, 10),
            one_rotor_link(0, 7, 6),
        ];

        let train = place_train(Vec2::ZERO, vec![rotor_props(0, 12)], &links);
        assert_eq!(train.len(), 4, "the first gear and one more per link");

        for (k, link) in links.iter().enumerate() {
            let (gear, next_gear) = (&train[k], &train[k + 1]);
            let from = rotor_on_layer(gear, link.layer);
            let to = rotor_on_layer(next_gear, link.layer);
            let what = format!("gear {} on gear {k}", k + 1);

            let distance = gear.at.distance(next_gear.at);
            assert_close_px(distance, meshing_distance(from.teeth, to.teeth), &what);

            // the next gear sits out along the gap clockwise after tooth n of `from`
            let single_tooth_angle = TAU / from.teeth as f32;
            let tooth_n_angle = from.angle + link.after_tooth as f32 * single_tooth_angle;
            let gap_angle = tooth_n_angle - 0.5 * single_tooth_angle;
            let gear_to_next = (next_gear.at - gear.at).to_angle();
            assert_same_direction(gear_to_next, gap_angle, &format!("{what}: direction"));

            // and the tooth 0 of `to` points back at `from`
            let next_to_gear = (gear.at - next_gear.at).to_angle();
            assert_same_direction(to.angle, next_to_gear, &format!("{what}: tooth 0"));

            assert_meshed(
                gear.at,
                from.angle,
                from.teeth,
                next_gear.at,
                to.angle,
                to.teeth,
            );
        }
    }

    /// A compound gear in the middle of a chain. The first link meshes on layer 0, with the
    /// compound gear's small rotor; its large rotor on layer 1 is locked to layer 0 and the
    /// second link meshes on layer 1. Each mesh uses its own layer's teeth and angle.
    ///
    ///     drive (12) ─layer 0─ [small (8) ═locked═ large (16)] ─layer 1─ out (6)
    #[test]
    fn a_link_meshes_the_rotors_on_its_layer() {
        let large_spawn_angle = 0.3;
        let compound = vec![
            rotor_props(0, 8),
            RotorProps {
                angle: large_spawn_angle,
                locked_to: Some(0),
                ..rotor_props(1, 16)
            },
        ];
        let links = [
            Link {
                layer: 0,
                after_tooth: 2,
                rotors: compound,
            },
            one_rotor_link(1, 5, 6),
        ];

        let train = place_train(Vec2::ZERO, vec![rotor_props(0, 12)], &links);
        assert_eq!(train.len(), 3, "drive, the compound gear, and out");
        let (drive_gear, compound_gear, out_gear) = (&train[0], &train[1], &train[2]);
        let drive = rotor_on_layer(drive_gear, 0);
        let small = rotor_on_layer(compound_gear, 0);
        let large = rotor_on_layer(compound_gear, 1);
        let out = rotor_on_layer(out_gear, 1);

        // layer 0: drive meshes with small, so the distance uses small's teeth
        let drive_to_compound = drive_gear.at.distance(compound_gear.at);
        assert_close_px(drive_to_compound, meshing_distance(12, 8), "drive to small");
        assert_meshed(
            drive_gear.at,
            drive.angle,
            12,
            compound_gear.at,
            small.angle,
            8,
        );

        // large is not on the link's layer, so it keeps its spawn angle and its lock
        assert_same_direction(
            large.angle,
            large_spawn_angle,
            "large keeps its spawn angle",
        );
        assert_eq!(large.locked_to, Some(0), "large keeps its lock");

        // layer 1: large meshes with out, so the distance uses large's teeth
        let compound_to_out = compound_gear.at.distance(out_gear.at);
        assert_close_px(compound_to_out, meshing_distance(16, 6), "large to out");

        // out sits along the gap clockwise after tooth 5 of large, from large's angle
        let single_tooth_angle_large = TAU / 16.0;
        let tooth_5_angle = large.angle + 5.0 * single_tooth_angle_large;
        let gap_angle = tooth_5_angle - 0.5 * single_tooth_angle_large;
        let compound_to_out_angle = (out_gear.at - compound_gear.at).to_angle();
        assert_same_direction(compound_to_out_angle, gap_angle, "out on large: direction");
        assert_meshed(compound_gear.at, large.angle, 16, out_gear.at, out.angle, 6);
    }

    /// A link on a layer where the gear before has no rotor cannot mesh with anything.
    #[test]
    #[should_panic(expected = "layer 1")]
    fn a_link_on_a_layer_the_gear_before_lacks_panics() {
        place_train(
            Vec2::ZERO,
            vec![rotor_props(0, 12)],
            &[one_rotor_link(1, 0, 8)],
        );
    }

    /// A link on a layer where the new gear has no rotor cannot mesh with anything.
    #[test]
    #[should_panic(expected = "layer 0")]
    fn a_link_on_a_layer_the_new_gear_lacks_panics() {
        let link = Link {
            layer: 0,
            after_tooth: 0,
            rotors: vec![rotor_props(1, 8)],
        };
        place_train(Vec2::ZERO, vec![rotor_props(0, 12)], &[link]);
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

    /// Every rotor is a sibling of the hub: `Children [ layer 0 -- layer 1 -- #Hub ]`, and its
    /// layer is its z-index.
    #[test]
    fn rotors_and_hub_are_siblings_under_the_gear() {
        let mut app = app();
        let world = app.world_mut();
        let rotors = vec![
            rotor_props(0, 8),
            RotorProps {
                angular_velocity: 1.0,
                ..rotor_props(1, 16)
            },
        ];

        let gear = spawn_gear_with_rotors(world, Vec2::ZERO, rotors);

        let siblings = children(world, gear);
        assert_eq!(siblings.len(), 3, "two rotors and the hub");
        let [layer_0, layer_1, hub] = siblings[..] else {
            unreachable!()
        };

        let teeth = |e: Entity| world.get::<Rotor>(e).map(|rotor| rotor.teeth);
        assert_eq!(teeth(layer_0), Some(8), "the rotor on layer 0");
        assert_eq!(teeth(layer_1), Some(16), "the rotor on layer 1");
        assert!(named(world, hub, "Hub"), "the hub comes after the rotors");

        assert!(world.get::<Driver>(layer_0).is_none(), "ω = 0: a follower");
        assert_eq!(world.get::<Driver>(layer_1).map(|d| d.omega), Some(1.0));

        let z = |e: Entity| world.get::<Transform>(e).unwrap().translation.z;
        assert!(
            z(layer_0) < z(layer_1) && z(layer_1) < z(hub),
            "a higher layer draws above a lower one, and the hub above all"
        );
    }

    /// The z-index comes from the layer, not from the place in the list: a layer-1 rotor
    /// draws at the same z on every gear, so gears that mesh on a layer draw together.
    #[test]
    fn rotors_on_the_same_layer_draw_at_the_same_z_on_every_gear() {
        let mut app = app();
        let world = app.world_mut();

        let two_layers = spawn_gear_with_rotors(
            world,
            Vec2::ZERO,
            vec![rotor_props(0, 8), rotor_props(1, 16)],
        );
        let layer_1_only = spawn_gear_with_rotors(world, Vec2::X * 1000.0, vec![rotor_props(1, 6)]);

        let z = |e: Entity| world.get::<Transform>(e).unwrap().translation.z;
        let [_, layer_1_of_two] = rotors_of(world, two_layers)[..] else {
            panic!("expected 2 rotors");
        };
        let [layer_1_alone] = rotors_of(world, layer_1_only)[..] else {
            panic!("expected 1 rotor");
        };
        assert_eq!(z(layer_1_of_two), z(layer_1_alone));
    }

    /// Each layer draws lighter than the one below, so the rings of a stack stand apart even in
    /// one base color.
    #[test]
    fn a_higher_layer_draws_lighter() {
        let mut app = app();
        let world = app.world_mut();
        // a mid tone, which can still get lighter (the default body color is white)
        let body_color = Color::srgb(0.2, 0.5, 0.5);
        let rotors = vec![rotor_props(0, 16), rotor_props(1, 8)];
        let gear = world
            .spawn_scene(bsn! { @Gear { @rotors: rotors, @body_color: body_color } })
            .unwrap()
            .id();

        let body_luminance = |rotor: Entity| {
            let body = children(world, rotor)
                .into_iter()
                .find(|&e| named(world, e, "Body"))
                .expect("a rotor has a #Body child");
            let material = &world.get::<MeshMaterial2d<ColorMaterial>>(body).unwrap().0;
            let materials = world.resource::<Assets<ColorMaterial>>();
            materials.get(material).unwrap().color.luminance()
        };
        let [layer_0, layer_1] = rotors_of(world, gear)[..] else {
            panic!("expected 2 rotors");
        };
        assert!(
            body_luminance(layer_1) > body_luminance(layer_0),
            "layer 1 must draw lighter than layer 0"
        );
    }

    /// The color of every mesh drawn for a rotor: its body and each of its teeth.
    fn drawn_colors(world: &World, rotor: Entity) -> Vec<Color> {
        let materials = world.resource::<Assets<ColorMaterial>>();
        children(world, rotor)
            .into_iter()
            .filter_map(|part| world.get::<MeshMaterial2d<ColorMaterial>>(part))
            .map(|material| materials.get(&material.0).unwrap().color)
            .collect()
    }

    /// A rotor's own color is used exactly, on its body and every tooth, with no shading for its
    /// layer. A rotor without one takes the gear's body color.
    #[test]
    fn a_rotor_declares_its_own_color() {
        let mut app = app();
        let world = app.world_mut();
        let gear_color = Color::srgb(0.2, 0.5, 0.5);
        let own_color = Color::srgb(0.9, 0.1, 0.1);
        let rotors = vec![
            rotor_props(0, 16),
            RotorProps {
                color: Some(own_color),
                ..rotor_props(1, 8)
            },
        ];
        let gear = world
            .spawn_scene(bsn! { @Gear { @rotors: rotors, @body_color: gear_color } })
            .unwrap()
            .id();

        let [without_color, with_color] = rotors_of(world, gear)[..] else {
            panic!("expected 2 rotors");
        };
        let without_color_parts = drawn_colors(world, without_color);
        let with_color_parts = drawn_colors(world, with_color);

        assert_eq!(without_color_parts.len(), 1 + 16, "a body and 16 teeth");
        assert!(
            without_color_parts.iter().all(|&color| color == gear_color),
            "no color of its own: the gear's body color (layer 0, so not lightened)"
        );
        assert_eq!(with_color_parts.len(), 1 + 8, "a body and 8 teeth");
        assert!(
            with_color_parts.iter().all(|&color| color == own_color),
            "its own color, exactly, although it is on layer 1"
        );
    }

    /// Teeth mesh only on one layer, so each rotor's collider is in its own layer and sees
    /// only that layer. Avian then never pairs rotors on different layers.
    #[test]
    fn each_rotor_collides_only_on_its_own_layer() {
        let mut app = app();
        let world = app.world_mut();

        let gear = spawn_gear_with_rotors(
            world,
            Vec2::ZERO,
            vec![rotor_props(0, 8), rotor_props(3, 16)],
        );

        let [layer_0, layer_3] = rotors_of(world, gear)[..] else {
            panic!("expected 2 rotors");
        };
        let layers = |e: Entity| world.get::<CollisionLayers>(e).copied();
        assert_eq!(
            layers(layer_0),
            Some(CollisionLayers::new(1u32 << 0, 1u32 << 0))
        );
        assert_eq!(
            layers(layer_3),
            Some(CollisionLayers::new(1u32 << 3, 1u32 << 3))
        );
    }

    /// `locked_to` names a layer; after the spawn, the rotor points at that rotor's entity,
    /// and the leader lists its followers, so the solver never looks layers up.
    #[test]
    fn a_locked_rotor_points_at_the_rotor_on_the_layer_it_names() {
        let mut app = app();
        let world = app.world_mut();
        let rotors = vec![
            rotor_props(0, 8),
            RotorProps {
                locked_to: Some(0),
                ..rotor_props(1, 16)
            },
        ];

        let gear = spawn_gear_with_rotors(world, Vec2::ZERO, rotors);

        let [leader, follower] = rotors_of(world, gear)[..] else {
            panic!("expected 2 rotors");
        };
        assert_eq!(
            world.get::<LockedTo>(follower).map(|locked| locked.0),
            Some(leader),
            "layer 1 is locked to layer 0"
        );
        assert_eq!(
            world
                .get::<LockedFollowers>(leader)
                .map(|followers| followers.to_vec()),
            Some(vec![follower]),
            "layer 0 lists layer 1 as its follower"
        );
        assert!(
            world.get::<LockedTo>(leader).is_none(),
            "layer 0 is locked to nothing"
        );
    }

    #[test]
    fn a_rotor_without_locked_to_is_free() {
        let mut app = app();
        let world = app.world_mut();

        let gear = spawn_gear(world, 10, Vec2::ZERO, 0.0);

        assert!(world.get::<LockedTo>(rotor_of(world, gear)).is_none());
    }

    /// Two rotors on one layer of one axle would be the same plane.
    #[test]
    #[should_panic(expected = "layer 1")]
    fn two_rotors_on_one_layer_of_a_gear_panic() {
        let mut app = app();
        let world = app.world_mut();

        spawn_gear_with_rotors(
            world,
            Vec2::ZERO,
            vec![rotor_props(1, 8), rotor_props(1, 16)],
        );
    }

    /// A lock to a layer with no rotor on this gear has nothing to turn with.
    #[test]
    #[should_panic(expected = "layer 2")]
    fn a_lock_to_an_empty_layer_panics() {
        let mut app = app();
        let world = app.world_mut();
        let rotors = vec![
            rotor_props(0, 8),
            RotorProps {
                locked_to: Some(2),
                ..rotor_props(1, 16)
            },
        ];

        spawn_gear_with_rotors(world, Vec2::ZERO, rotors);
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
