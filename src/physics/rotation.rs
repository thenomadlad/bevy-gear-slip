use bevy::prelude::*;

use crate::physics::PhysicsSet;

pub(super) fn plugin(app: &mut App) {
    app.add_systems(FixedUpdate, apply_rotation.in_set(PhysicsSet));
}

#[derive(Component, Default, Clone, Debug)]
pub(crate) struct AngularVelocity(pub f32);

#[derive(Component, Default, Clone, Debug)]
pub(crate) struct Driver;

impl AngularVelocity {
    fn to_quat_displacement(&self, delta: std::time::Duration) -> Quat {
        Quat::from_rotation_z(delta.as_secs_f32() * self.0)
    }
}

fn apply_rotation(rotatables: Query<(&mut Transform, &AngularVelocity)>, time: Res<Time>) {
    for (mut transform, rotation) in rotatables {
        transform.rotate(rotation.to_quat_displacement(time.delta()));
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use bevy::ecs::system::RunSystemOnce;

    use super::*;

    fn world_after(delta: Duration) -> World {
        let mut world = World::new();
        let mut time = Time::<()>::default();
        time.advance_by(delta);
        world.insert_resource(time);
        world
    }

    fn z_angle(world: &World, entity: Entity) -> f32 {
        world.get::<Transform>(entity).unwrap().rotation.to_euler(EulerRot::XYZ).2
    }

    #[test]
    fn rotates_by_velocity_times_delta() {
        let mut world = world_after(Duration::from_millis(500));
        let ccw = world.spawn((Transform::default(), AngularVelocity(2.0))).id();
        let cw = world.spawn((Transform::default(), AngularVelocity(-1.0))).id();

        world.run_system_once(apply_rotation).unwrap();

        // Positive is anticlockwise (+Z), negative is clockwise.
        assert!((z_angle(&world, ccw) - 1.0).abs() < 1e-5);
        assert!((z_angle(&world, cw) + 0.5).abs() < 1e-5);
    }

    #[test]
    fn ignores_entities_without_velocity() {
        let mut world = world_after(Duration::from_secs(1));
        let still = world.spawn(Transform::default()).id();

        world.run_system_once(apply_rotation).unwrap();

        assert_eq!(world.get::<Transform>(still).unwrap().rotation, Quat::IDENTITY);
    }
}
