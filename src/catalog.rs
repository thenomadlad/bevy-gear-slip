//! The menu: gears to order and combine.
//!
//! Each dish is the rotor stack of one gear, a `Vec<RotorProps>`. Serve it as the first gear of
//! `place_train(at, dish, …)`, as the next gear of a chain with `then(layer, after_tooth, dish)`,
//! or on its own with `@Gear { @rotors: dish }`.
//!
//! Layer 0 is the bottom of a stack. Teeth only mesh between rotors on the same layer, so a
//! chain that goes on through one rotor of a stack has to continue on that rotor's layer.
//!
//! Stacks are built like a cake: the largest rotor at the bottom, smaller ones on top. A higher
//! layer draws above a lower one, so this keeps every rotor in sight.
//!
//! ```ignore
//! // a motor on layer 1 turns the small top of a compound gear; the large bottom then drives a
//! // small gear on layer 0, four times as fast as the motor
//! place_train(at, motor_on(1, 12, 1.0), &[then(1, 0, compound(16, 8)), then(0, 14, plain(6))]);
//! ```

use bevy::prelude::*;

use crate::graphics::gear::{Link, RotorProps, layer_color};

/// Every rotor on the menu declares its own color, by role, lighter for each layer up: a free
/// rotor is teal, a motor is amber, and a rotor locked to another is violet. Repaint any dish
/// with `painted`.
pub(crate) const FREE_COLOR: Color = Color::srgb_u8(0x1F, 0x8A, 0x8A); // teal
pub(crate) const MOTOR_COLOR: Color = Color::srgb_u8(0xD9, 0x7B, 0x29); // amber
pub(crate) const LOCKED_COLOR: Color = Color::srgb_u8(0x8E, 0x5B, 0xB5); // violet

// --- starters: one rotor ---

/// One free rotor on layer 0. It turns only when something meshes with it.
pub(crate) fn plain(teeth: u8) -> Vec<RotorProps> {
    plain_on(0, teeth)
}

/// One free rotor on `layer`, to mesh with a rotor of a stack on that layer.
pub(crate) fn plain_on(layer: u8, teeth: u8) -> Vec<RotorProps> {
    vec![rotor(layer, teeth)]
}

/// One rotor on layer 0 that turns at `omega` by itself: a motor.
pub(crate) fn motor(teeth: u8, omega: f32) -> Vec<RotorProps> {
    motor_on(0, teeth, omega)
}

/// A motor on `layer`, to drive a rotor of a stack on that layer.
pub(crate) fn motor_on(layer: u8, teeth: u8, omega: f32) -> Vec<RotorProps> {
    vec![driving(rotor(layer, teeth), omega)]
}

// --- mains: locked stacks, one rigid piece ---

/// A compound gear: `large` on layer 0 and `small` on layer 1, locked together. Feed the small
/// top and take off from the large bottom to slow the train down; the other way round to speed
/// it up.
pub(crate) fn compound(large_teeth: u8, small_teeth: u8) -> Vec<RotorProps> {
    let mut rotors = stack(&[large_teeth, small_teeth]);
    rotors[1] = locked(rotors[1], 0);
    rotors
}

/// A motor that turns two layers: `large` on layer 0 drives at `omega`, and `small` on layer 1
/// is locked to it.
pub(crate) fn compound_motor(large_teeth: u8, small_teeth: u8, omega: f32) -> Vec<RotorProps> {
    let mut rotors = compound(large_teeth, small_teeth);
    rotors[0] = driving(rotors[0], omega);
    rotors
}

/// Three layers on one axle, largest at the bottom: `middle` is locked to `large`, and `small`
/// turns freely on top.
pub(crate) fn tower(large_teeth: u8, middle_teeth: u8, small_teeth: u8) -> Vec<RotorProps> {
    let mut rotors = stack(&[large_teeth, middle_teeth, small_teeth]);
    rotors[1] = locked(rotors[1], 0);
    rotors
}

// --- sides: free stacks, sharing only an axle ---

/// Two free rotors on one axle, `large` on layer 0 and `small` on layer 1. They share the hub
/// and nothing else.
pub(crate) fn free_stack(large_teeth: u8, small_teeth: u8) -> Vec<RotorProps> {
    stack(&[large_teeth, small_teeth])
}

/// Two motors on one axle, each at its own speed. Opposite ways is fine: they are not locked.
pub(crate) fn twin_motors(
    (large_teeth, large_omega): (u8, f32),
    (small_teeth, small_omega): (u8, f32),
) -> Vec<RotorProps> {
    let rotors = stack(&[large_teeth, small_teeth]);
    vec![
        driving(rotors[0], large_omega),
        driving(rotors[1], small_omega),
    ]
}

// --- specials ---

/// A clutch: a free stack whose small top locks to its large bottom while the game runs.
/// Insert `LockedTo(bottom)` on the top rotor to engage it, and remove it to let go.
pub(crate) fn clutch(large_teeth: u8, small_teeth: u8) -> Vec<RotorProps> {
    free_stack(large_teeth, small_teeth)
}

/// Two motors locked together that disagree on speed: the axle jams, and every gear joined
/// to it stops.
pub(crate) fn fighting_motors(large: (u8, f32), small: (u8, f32)) -> Vec<RotorProps> {
    let mut motors = twin_motors(large, small);
    motors[1] = locked(motors[1], 0);
    motors
}

// --- how dishes go together ---

/// Repaints a dish: one color per rotor, bottom layer first. A rotor keeps its color if
/// `colors` runs out.
pub(crate) fn painted(dish: Vec<RotorProps>, colors: &[Color]) -> Vec<RotorProps> {
    dish.into_iter()
        .enumerate()
        .map(|(index, rotor)| RotorProps {
            color: colors.get(index).copied().or(rotor.color),
            ..rotor
        })
        .collect()
}

/// The next gear of a chain: `dish` meshes on `layer`, with its tooth 0 in the gap clockwise
/// after tooth `after_tooth` of the gear before.
pub(crate) fn then(layer: u8, after_tooth: u8, dish: Vec<RotorProps>) -> Link {
    Link {
        layer,
        after_tooth,
        rotors: dish,
    }
}

/// Rotors from the bottom layer up, largest first. A higher layer draws above a lower one,
/// so a smaller rotor on a larger one leaves both in sight; the other way round, the larger
/// rotor hides the smaller one.
fn stack(teeth_bottom_up: &[u8]) -> Vec<RotorProps> {
    debug_assert!(
        teeth_bottom_up.windows(2).all(|pair| pair[0] >= pair[1]),
        "stack rotors largest first, so the smaller ones on top stay in sight: {teeth_bottom_up:?}"
    );
    teeth_bottom_up
        .iter()
        .enumerate()
        .map(|(layer, &teeth)| rotor(layer as u8, teeth))
        .collect()
}

fn rotor(layer: u8, teeth: u8) -> RotorProps {
    RotorProps {
        layer,
        teeth,
        color: Some(layer_color(FREE_COLOR, layer)),
        ..default()
    }
}

fn driving(rotor: RotorProps, omega: f32) -> RotorProps {
    RotorProps {
        angular_velocity: omega,
        color: Some(layer_color(MOTOR_COLOR, rotor.layer)),
        ..rotor
    }
}

fn locked(rotor: RotorProps, to_layer: u8) -> RotorProps {
    RotorProps {
        locked_to: Some(to_layer),
        color: Some(layer_color(LOCKED_COLOR, rotor.layer)),
        ..rotor
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One of every dish, with sample sizes.
    fn the_whole_menu() -> Vec<(&'static str, Vec<RotorProps>)> {
        vec![
            ("plain", plain(8)),
            ("plain_on", plain_on(2, 8)),
            ("motor", motor(12, 1.0)),
            ("motor_on", motor_on(1, 12, 1.0)),
            ("compound", compound(16, 8)),
            ("compound_motor", compound_motor(16, 8, 1.0)),
            ("tower", tower(14, 10, 8)),
            ("free_stack", free_stack(16, 8)),
            ("twin_motors", twin_motors((12, 1.0), (8, -1.0))),
            ("clutch", clutch(16, 8)),
            ("fighting_motors", fighting_motors((12, 1.0), (8, -1.0))),
        ]
    }

    /// The same rules the gear scene checks at spawn: one rotor per layer, and every lock
    /// names a layer that has a rotor.
    #[test]
    fn every_dish_is_a_valid_gear() {
        for (name, dish) in the_whole_menu() {
            for (index, rotor) in dish.iter().enumerate() {
                let layer_taken = dish[..index].iter().any(|other| other.layer == rotor.layer);
                assert!(!layer_taken, "{name}: two rotors on layer {}", rotor.layer);

                if let Some(leader_layer) = rotor.locked_to {
                    let leader_exists = dish.iter().any(|other| other.layer == leader_layer);
                    assert!(leader_exists, "{name}: lock to empty layer {leader_layer}");
                }
            }
        }
    }

    /// Every stack in the menu puts its largest rotor at the bottom, so nothing hides.
    #[test]
    fn every_stack_gets_smaller_towards_the_top() {
        for (name, dish) in the_whole_menu() {
            let teeth_bottom_up: Vec<u8> = dish.iter().map(|rotor| rotor.teeth).collect();
            assert!(
                teeth_bottom_up.windows(2).all(|pair| pair[0] >= pair[1]),
                "{name}: {teeth_bottom_up:?}"
            );
        }
    }

    #[test]
    #[should_panic(expected = "largest first")]
    fn a_stack_with_a_small_rotor_at_the_bottom_panics() {
        compound(8, 16);
    }

    /// Each rotor declares its own color by role, lighter for each layer up.
    #[test]
    fn every_rotor_on_the_menu_declares_its_role_color() {
        assert_eq!(
            plain(8)[0].color,
            Some(FREE_COLOR),
            "a free rotor on layer 0"
        );
        assert_eq!(
            motor(12, 1.0)[0].color,
            Some(MOTOR_COLOR),
            "a motor on layer 0"
        );

        let compound = compound(16, 8);
        assert_eq!(compound[0].color, Some(FREE_COLOR), "the free bottom");
        assert_eq!(
            compound[1].color,
            Some(layer_color(LOCKED_COLOR, 1)),
            "the locked top, one layer up"
        );

        let free_stack = free_stack(16, 8);
        assert_ne!(
            free_stack[0].color, free_stack[1].color,
            "two free rotors still stand apart by layer"
        );

        for (name, dish) in the_whole_menu() {
            assert!(
                dish.iter().all(|rotor| rotor.color.is_some()),
                "{name}: every rotor declares a color"
            );
        }
    }

    #[test]
    fn painted_repaints_bottom_up_and_keeps_the_rest() {
        let red = Color::srgb(1.0, 0.0, 0.0);

        let repainted = painted(tower(14, 10, 8), &[red]);

        assert_eq!(
            repainted[0].color,
            Some(red),
            "the bottom takes the first color"
        );
        assert_eq!(
            repainted[1].color,
            tower(14, 10, 8)[1].color,
            "the rest keep their own colors"
        );
    }

    #[test]
    fn a_clutch_starts_free_and_fighting_motors_start_locked() {
        assert!(clutch(16, 8).iter().all(|rotor| rotor.locked_to.is_none()));
        assert_eq!(fighting_motors((12, 1.0), (8, -1.0))[1].locked_to, Some(0));
    }
}
