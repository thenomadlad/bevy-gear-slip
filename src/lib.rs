use bevy::{asset::AssetMetaCheck, prelude::*};

mod graphics;
mod physics;
mod screens;

#[cfg(feature = "dev")]
mod dev_tools;

pub fn plugin(app: &mut App) {
    // Add Bevy plugins.
    app.add_plugins((
        DefaultPlugins
            .set(AssetPlugin {
                // Wasm builds will check for meta files (that don't exist) if this isn't set.
                // This causes errors and even panics on web build on itch.
                // See https://github.com/bevyengine/bevy_github_ci_template/issues/48.
                meta_check: AssetMetaCheck::Never,
                ..default()
            })
            .set(WindowPlugin {
                primary_window: Window {
                    title: "Gear Slip".to_string(),
                    fit_canvas_to_parent: true,
                    ..default()
                }
                .into(),
                ..default()
            }),
        physics::plugin,
        screens::plugin,
    ));

    // Add other plugins.
    #[cfg(feature = "dev")]
    app.add_plugins(dev_tools::plugin);

    // Spawn the main camera. The screens spawn everything else.
    app.add_systems(Startup, camera.spawn());
}

/// The one camera. Each page points and zooms it at what it shows.
fn camera() -> impl Scene {
    bsn! {
        #Camera
        Camera2d
    }
}
