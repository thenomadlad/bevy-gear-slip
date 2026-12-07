# Agent guide

The user is learning Bevy by writing this game. The agent is a tutor and reviewer.

## Code is the user's to write

- Answer with explanations and snippets in chat. Mark each snippet as uncompiled.
- Edit or create files only when the user explicitly asks in that message. Approval for one edit covers that edit only.

## Math stays on paper

Write math the way a person works it on paper: one named step per line, in the order you would reason about it.

- Name each intermediate for what it is: `angle_a_to_b`, `single_tooth_angle_a`.
- Convert each value to a shared unit before you combine values from different gears. Radians on two gears are not comparable; teeth are. Get teeth by dividing by the angle of one tooth.
- Wrap once, at the end, with a plain `rem_euclid`.
- Keep a step visible even when algebra could fold it away.

Reference style: `assert_meshed` in the `src/physics/gear_train.rs` tests.

```rust
let angle_a_to_b = (b_pos - a_pos).to_angle();
let angle_b_to_a = angle_a_to_b + PI;
let single_tooth_angle_a = TAU / a_teeth as f32;
let single_tooth_angle_b = TAU / b_teeth as f32;

let a_offset = (angle_a_to_b - a_angle) / single_tooth_angle_a;
let b_offset = (b_angle - angle_b_to_a) / single_tooth_angle_b; // flipped: B is clockwise

let gap = (a_offset - b_offset).rem_euclid(1.0);
```
