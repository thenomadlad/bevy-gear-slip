use bevy::prelude::*;

use crate::physics::rotation::{AngularVelocity, Driver};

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
            let angle = i as f32 * std::f32::consts::TAU / count as f32;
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
    use super::*;

    #[test]
    fn tooth_arc_length_is_constant() {
        for teeth in [6, 12, 40] {
            let arc = std::f32::consts::TAU * body_radius(teeth) / teeth as f32;
            assert!((arc - TOOTH_PITCH).abs() < 1e-4, "{teeth} teeth: arc {arc}");
        }
    }

    #[test]
    fn meshing_distance_puts_tooth_tips_on_the_other_body() {
        // Each tooth sticks out TOOTH_SIZE / 2 past its body circle.
        let expected = body_radius(12) + body_radius(6) + TOOTH_SIZE / 2.0;
        assert!((meshing_distance(12, 6) - expected).abs() < 1e-4);
        assert_eq!(meshing_distance(12, 6), meshing_distance(6, 12));
    }
}
