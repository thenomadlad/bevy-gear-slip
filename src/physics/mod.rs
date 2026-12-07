use avian2d::PhysicsPlugins;
use bevy::prelude::*;

pub(crate) mod gear_train;

pub(super) fn plugin(app: &mut App) {
    app.add_plugins(PhysicsPlugins::default())
        .add_plugins((gear_train::plugin,));
}
