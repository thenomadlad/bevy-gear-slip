use bevy::prelude::*;

pub(crate) mod collision;
pub(crate) mod rotation;

#[derive(SystemSet, Clone, Debug, Hash, PartialEq, Eq)]
struct PhysicsSet;

pub(super) fn plugin(app: &mut App) {
    app.add_plugins((collision::plugin, rotation::plugin));
}
