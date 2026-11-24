use bevy::prelude::*;

#[derive(SceneComponent, Default, Clone, Debug)]
pub(crate) struct SootBall;

impl SootBall {
    fn scene() -> impl Scene {
        bsn! {
            Transform
            Visibility
            Children [
                Mesh2d(asset_value(Circle::new(50.0)))
                MeshMaterial2d::<ColorMaterial>(asset_value(Color::BLACK))
                Transform::from_xyz(0.0, 0.0, 0.0)
            ]
        }
    }
}
