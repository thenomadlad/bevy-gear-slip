//! Widgets that every page shares, like a web app's components: buttons that link to a page,
//! a centered page column, a toolbar for touch screens, and a line of help text.

use bevy::{
    picking::hover::Hovered,
    prelude::*,
    ui_widgets::{self, Activate},
};

use super::Screen;

pub(super) fn plugin(app: &mut App) {
    app.add_observer(follow_button)
        .add_systems(Update, highlight_hovered_buttons);
}

/// What a button does when it is activated: clicked, or Enter or Space while focused.
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ButtonAction {
    /// A link: go to this page.
    GoTo(Screen),
    /// Close the game.
    Quit,
}

fn follow_button(
    activate: On<Activate>,
    actions: Query<&ButtonAction>,
    mut next_screen: ResMut<NextState<Screen>>,
    mut exit: MessageWriter<AppExit>,
) {
    let Ok(&action) = actions.get(activate.entity) else {
        return;
    };
    match action {
        ButtonAction::GoTo(screen) => next_screen.set(screen),
        ButtonAction::Quit => {
            exit.write(AppExit::Success);
        }
    }
}

const TITLE_COLOR: Color = Color::srgb_u8(0xF2, 0xE6, 0xD0);
const BUTTON_COLOR: Color = Color::srgb_u8(0x2E, 0x3A, 0x48);
const BUTTON_HOVER_COLOR: Color = Color::srgb_u8(0xD9, 0x7B, 0x29); // the motors' amber
const BUTTON_TEXT_COLOR: Color = Color::srgb_u8(0xF2, 0xE6, 0xD0);
const HINT_COLOR: Color = Color::srgb_u8(0xA8, 0xB0, 0xB8);
/// Behind a hint, so it stays readable over the gears.
const HINT_BACKING: Color = Color::srgba(0.09, 0.10, 0.12, 0.8);

/// A page with a title and a column of buttons, centered on the screen. It is gone when the
/// game leaves `screen`.
pub(super) fn page_column(
    screen: Screen,
    title: &'static str,
    buttons: Vec<impl Scene + 'static>,
) -> impl Scene {
    bsn! {
        Node {
            width: percent(100),
            height: percent(100),
            flex_direction: FlexDirection::Column,
            justify_content: JustifyContent::Center,
            align_items: AlignItems::Center,
            row_gap: px(16),
        }
        ~{DespawnOnExit(screen)}
        Children [
            // 56 px fits "Gear Slip" across a 390 px phone with room to spare
            Text({title.to_string()})
            TextFont { font_size: FontSize::Px(56.0) }
            TextColor(TITLE_COLOR)
            Node { margin: UiRect::bottom(px(24)) }
            --
            { buttons }
        ]
    }
}

/// A large button for a page column. `action` is any component: a `ButtonAction` link, or a
/// page's own marker that the page observes.
pub(super) fn button(label: &'static str, action: impl Component + Clone + Unpin) -> impl Scene {
    styled_button(label, action, Vec2::new(280.0, 64.0), 32.0)
}

/// A smaller button for a page's toolbar.
pub(super) fn toolbar_button(
    label: &'static str,
    action: impl Component + Clone + Unpin,
) -> impl Scene {
    styled_button(label, action, Vec2::new(150.0, 52.0), 24.0)
}

fn styled_button(
    label: &'static str,
    action: impl Component + Clone + Unpin,
    size: Vec2,
    font_size: f32,
) -> impl Scene {
    bsn! {
        ui_widgets::Button
        Hovered
        ~{action}
        Node {
            width: px(size.x),
            height: px(size.y),
            justify_content: JustifyContent::Center,
            align_items: AlignItems::Center,
            border_radius: BorderRadius::all(px(8)),
        }
        BackgroundColor(BUTTON_COLOR)
        Children [
            Text({label.to_string()})
            TextFont { font_size: FontSize::Px(font_size) }
            TextColor(BUTTON_TEXT_COLOR)
        ]
    }
}

/// A row for buttons in the top-left corner, for touch screens that have no keyboard. A page
/// puts its buttons in it with `Children [ @{toolbar_button(..)} -- .. ]`. It is gone when the
/// game leaves `screen`.
pub(super) fn toolbar(screen: Screen) -> impl Scene {
    bsn! {
        Node {
            position_type: PositionType::Absolute,
            top: px(16),
            left: px(16),
            column_gap: px(12),
        }
        ~{DespawnOnExit(screen)}
    }
}

fn highlight_hovered_buttons(
    mut buttons: Query<
        (&Hovered, &mut BackgroundColor),
        (With<ui_widgets::Button>, Changed<Hovered>),
    >,
) {
    for (hovered, mut background) in &mut buttons {
        background.0 = if hovered.get() {
            BUTTON_HOVER_COLOR
        } else {
            BUTTON_COLOR
        };
    }
}

/// A line of help text at the bottom left of the screen, wrapped to fit. It is gone when the game leaves
/// `screen`.
pub(super) fn hint(screen: Screen, text: &'static str) -> impl Scene {
    bsn! {
        Node {
            position_type: PositionType::Absolute,
            bottom: px(16),
            left: px(16),
            // wrap on a narrow phone screen
            max_width: percent(90),
            padding: UiRect::axes(px(10), px(6)),
            border_radius: BorderRadius::all(px(6)),
        }
        BackgroundColor(HINT_BACKING)
        Text({text.to_string()})
        TextFont { font_size: FontSize::Px(20.0) }
        TextColor(HINT_COLOR)
        ~{DespawnOnExit(screen)}
    }
}
