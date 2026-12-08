//! The game's pages, one module each, like routes in a web app. A page spawns what it shows
//! when the game goes to it, and everything it spawned is gone when the game leaves it.
//! Buttons are links (`ui::ButtonAction::GoTo`), and Esc goes back to the menu from any page.

use bevy::{input::common_conditions::input_just_pressed, prelude::*};

mod demo;
mod menu;
mod play;
mod settings;
mod ui;

#[derive(States, Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub(crate) enum Screen {
    /// The main menu, with a button for each other page.
    #[default]
    Menu,
    /// The examples grid: one small gear train for each idea.
    Demo,
    /// The board the soot ball moves across.
    Play,
    /// A placeholder, to fill in as the game grows.
    Settings,
}

pub(crate) fn plugin(app: &mut App) {
    app.init_state::<Screen>()
        .add_plugins((
            ui::plugin,
            menu::plugin,
            demo::plugin,
            play::plugin,
            settings::plugin,
        ))
        .add_systems(
            Update,
            go_to_menu
                .run_if(not(in_state(Screen::Menu)))
                .run_if(input_just_pressed(KeyCode::Escape)),
        );
}

fn go_to_menu(mut next_screen: ResMut<NextState<Screen>>) {
    next_screen.set(Screen::Menu);
}

#[cfg(test)]
mod tests {
    use super::{
        test_support::{app, button, count, press, press_escape, screen},
        ui::ButtonAction,
        *,
    };
    use crate::graphics::{gear::Gear, soot::SootBall};

    #[test]
    fn the_game_opens_on_the_menu() {
        let mut app = app();

        assert_eq!(screen(&app), Screen::Menu);
        for page in [Screen::Play, Screen::Demo, Screen::Settings] {
            let action = ButtonAction::GoTo(page);
            assert!(button(&mut app, action).is_some(), "a {action:?} button");
        }
        assert_eq!(count::<Gear>(&mut app), 0, "no gears behind the menu");
    }

    #[test]
    fn the_demo_button_opens_the_examples_grid() {
        let mut app = app();

        press(&mut app, ButtonAction::GoTo(Screen::Demo));

        assert_eq!(screen(&app), Screen::Demo);
        assert_eq!(count::<Gear>(&mut app), 36, "every gear of the 12 examples");
        assert!(
            button(&mut app, ButtonAction::GoTo(Screen::Play)).is_none(),
            "the menu is gone"
        );
    }

    #[test]
    fn the_play_button_opens_the_board_with_the_soot_ball() {
        let mut app = app();

        press(&mut app, ButtonAction::GoTo(Screen::Play));

        assert_eq!(screen(&app), Screen::Play);
        assert_eq!(count::<Gear>(&mut app), 10, "the long chain");
        assert_eq!(count::<SootBall>(&mut app), 1, "one soot ball to move");
    }

    /// Leaving a screen takes everything it spawned with it.
    #[test]
    fn escape_goes_back_to_the_menu_and_clears_the_scene() {
        let mut app = app();
        press(&mut app, ButtonAction::GoTo(Screen::Demo));

        press_escape(&mut app);

        assert_eq!(screen(&app), Screen::Menu);
        assert_eq!(count::<Gear>(&mut app), 0, "the examples grid is gone");
        assert!(
            button(&mut app, ButtonAction::GoTo(Screen::Demo)).is_some(),
            "the menu is back"
        );
    }

    #[test]
    fn escape_on_the_menu_stays_on_the_menu() {
        let mut app = app();

        press_escape(&mut app);

        assert_eq!(screen(&app), Screen::Menu);
        assert!(button(&mut app, ButtonAction::GoTo(Screen::Play)).is_some());
    }

    #[test]
    fn settings_has_a_way_back() {
        let mut app = app();

        press(&mut app, ButtonAction::GoTo(Screen::Settings));
        assert_eq!(screen(&app), Screen::Settings);

        press(&mut app, ButtonAction::GoTo(Screen::Menu));
        assert_eq!(screen(&app), Screen::Menu);
    }

    /// Touch screens have no Esc key: the Demo and Play pages have a Menu button instead.
    #[test]
    fn the_demo_and_play_pages_have_a_menu_button() {
        for page in [Screen::Demo, Screen::Play] {
            let mut app = app();
            press(&mut app, ButtonAction::GoTo(page));

            press(&mut app, ButtonAction::GoTo(Screen::Menu));

            assert_eq!(screen(&app), Screen::Menu, "back from {page:?}");
            assert_eq!(count::<Gear>(&mut app), 0, "{page:?} cleaned up");
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[test]
    fn quit_asks_the_game_to_close() {
        let mut app = app();

        press(&mut app, ButtonAction::Quit);

        assert_eq!(app.should_exit(), Some(AppExit::Success));
    }
}

/// Helpers for every page's tests: an app with no window, and ways to press its buttons.
#[cfg(test)]
pub(super) mod test_support {
    use bevy::{
        asset::AssetPlugin,
        input::{
            mouse::{AccumulatedMouseMotion, MouseWheel},
            touch::Touches,
        },
        scene::ScenePlugin,
        state::app::StatesPlugin,
        ui_widgets::Activate,
        window::WindowResized,
    };

    use super::{ui::ButtonAction, *};

    /// The screens with no window: states, scenes, the assets the gear scenes make, and the
    /// input the pages read. Keys are pressed by hand, and buttons by triggering `Activate`, as
    /// a click, a tap, or Enter would.
    pub(super) fn app() -> App {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            StatesPlugin,
            AssetPlugin::default(),
            ScenePlugin,
        ))
        .init_asset::<Mesh>()
        .init_asset::<ColorMaterial>()
        .init_resource::<ButtonInput<KeyCode>>()
        .init_resource::<ButtonInput<MouseButton>>()
        .init_resource::<AccumulatedMouseMotion>()
        .init_resource::<Touches>()
        .add_message::<MouseWheel>()
        .add_message::<WindowResized>()
        .add_plugins(plugin);
        // the first update enters the starting screen
        app.update();
        app
    }

    pub(super) fn screen(app: &App) -> Screen {
        *app.world().resource::<State<Screen>>().get()
    }

    pub(super) fn count<C: Component>(app: &mut App) -> usize {
        let world = app.world_mut();
        world.query::<&C>().iter(world).count()
    }

    /// The button on screen that does `action`, if there is one.
    pub(super) fn button(app: &mut App, action: ButtonAction) -> Option<Entity> {
        let world = app.world_mut();
        world
            .query::<(Entity, &ButtonAction)>()
            .iter(world)
            .find(|&(_, &button_action)| button_action == action)
            .map(|(entity, _)| entity)
    }

    /// Activates a button, as a click or a tap would, and lets the next frame run.
    pub(super) fn activate(app: &mut App, entity: Entity) {
        app.world_mut().trigger(Activate { entity });
        app.update();
    }

    /// Activates the button that does `action`.
    #[track_caller]
    pub(super) fn press(app: &mut App, action: ButtonAction) {
        let entity = button(app, action)
            .unwrap_or_else(|| panic!("no {action:?} button on the {:?} screen", screen(app)));
        activate(app, entity);
    }

    /// Presses Esc for one frame, then lets the screen change in the next one.
    pub(super) fn press_escape(app: &mut App) {
        let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
        keys.press(KeyCode::Escape);
        app.update();
        app.world_mut()
            .resource_mut::<ButtonInput<KeyCode>>()
            .reset_all();
        app.update();
    }
}
