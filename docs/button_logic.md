# Buttons

## Supported button modes
Button modes are defined for each button in the profile, and determine the behavior (when and under which conditions) the assigned actions will be triggered, in relation to the physical operations performed on the button.

| MODE | MODIFIERS |
| - | - |
| NORMAL | Flick, Sequence
| HOLD | Immediate, Long
| DOUBLE | Immediate
| HOLD + DOUBLE | Immediate, Long
| STICKY | -

### NORMAL mode
When the physical button is pressed, the defined actions are engaged.

When the physical button is released, the defined actions are disengaged.

It is compatible with the "Flick" modifier (`ButtonMode.FLICK` on the wire), which fires the defined actions as a decelerating burst of presses (see `profile_scroll_flick` in profile.c) instead of a plain press held for the physical press duration. The whole burst fires on the press edge and self-manages its own release timing; the physical release does nothing (there is no "held" state to release). This is the same burst mechanism used by the Alpakka Lite scroll wheel switches and the bindable `MOUSE_SCROLL_FLICK_UP`/`MOUSE_SCROLL_FLICK_DOWN` actions (see `docs/ctrl_protocol.md`), generalized to any bound action, not just scroll notches. It shares that mechanism's `SCROLL_BUTTONS` notch-count/timing config. Not currently combinable with HOLD, DOUBLE, STICKY, or Sequence (the app only offers it for plain NORMAL buttons).

It is also compatible with the "Sequence" modifier (`ButtonMode.SEQUENCE` on the wire), which on press clicks the defined "primary" actions, waits an adjustable delay, then clicks the "secondary" actions (the same action group HOLD uses for its long-press actions), instead of a plain press of the primary actions. Like Flick, the whole two-click sequence fires on the press edge and self-manages its own release timing; the physical release does nothing. Useful for binding two presses that must land in order with a gap between them (e.g. a game that only registers the second key if it arrives after the first has been processed). The delay is configured per button (`CtrlButton.sequence_delay` in ctrl.h, in 10ms steps, 0-2550ms). Not currently combinable with HOLD, DOUBLE, STICKY, or Flick (the app only offers it for plain NORMAL buttons).

### HOLD mode
When the physical button is pressed for a short period (shorter than the specified threshold) and released, the defined "short" actions are engaged and immediately disengaged. The delay between the press and release is considered a tradeoff compromise (activation lag).

When the physical button is pressed for a long period (longer than the specified threshold), the defined "long" actions are engaged. Then when the physical button is released the "long" actions are disengaged. In this case the "short" actions are never engaged.

It is compatible with the "LONG" modifier, which increases the time threshold, and therefore how long the button has to be pressed to be considered a long press.

It is compatible with the "IMMEDIATE" modifier, which will make the "short" actions to always be engaged immediately on button press, regardless of the press being considered long press or not later. In the case of a long press, both "short" and "long" set of actions will coexist until the physical button release makes them both to be disengaged. This modifier removes the "activation lag" of the "short" actions, in the cases in which is acceptable to have both set of actions being engaged, but does not change the behavior of the "long" actions.

### DOUBLE mode (aka double press)
When the physical button is pressed a single time (there is a brief delay until is determined that there is no subsequent press) the defined "single" actions are engaged and immediately disengaged. The delay between the initial press and the waiting period for a potential second press is considered a tradeoff compromise (activation lag).

When the physical button is pressed twice (fast enough to be considered double press) the defined "double" actions are engaged. Then when the physical button is released the "double" actions are disengaged.

It is compatible with the "IMMEDIATE" modifier, which will make the "single" actions to always be engaged immediately on button press, regardless of subsequent button presses being considered double press or not later. In the case of a double press, both "single" and "double" sets of actions will coexist until the physical button release makes them both to be disengaged. This modifier removes the "activation lag" of the "single" press, in the cases in which is acceptable to have both set of actions being engaged, but does not change the behavior of the "double" press.

### HOLD and DOUBLE modes combined
When the physical button is pressed a single time (there is a brief delay until is determined that there is no subsequent press), then this initial press will be evaluated for "short" or "long" according to the rules of the HOLD mode.

When the physical button is pressed twice (fast enough to be considered double press) the defined "double" actions are engaged. Then when the physical button is released the "double" actions are disengaged.

The combination of HOLD and DOUBLE logics could be implemented in different ways. The supported combination is `((short OR long) OR double)`. There is no support for determining if holding the button after a double press is considered long or not.

It is compatible with the "LONG" modifier, which increases the (long press) time threshold, and therefore how long the button has to be pressed to be considered a long press.

It is compatible with the "IMMEDIATE" modifier, which will make the "short" actions to always be engaged immediately on button press, regardless of subsequent button presses being considered long press or double press later. In the case of a long press, both "short" and "long" sets of actions will coexist until the physical button release makes them both to be disengaged. In the case of a double press, "short" actions will be engaged/disengaged in the first press/release, and "double actions" will be engaged/disengaged in the second press/release. This modifier removes the "activation lag", in the cases in which is acceptable to have both set of actions being engaged.

### STICKY mode (aka home-cycle)
When the home button is held, the first press on the complementary physical button will engage both "main" and "cycle" sets of actions.

On complementary physical button release, "cycle" actions are disengaged.

On subsequent complementary physical button presses, only "cycle" actions are engaged again.

On home button release, both "main" and "cycle" set of actions are disengaged.

This mode was required for implementing "alt-tabbing" in the home profile, being alt the "main" action, and tab the "cycle" action that can be triggered repeatedly while alt is held.


## Hold state diagram
```mermaid
flowchart
    style START fill:green
    style SUSTAIN fill:orange,color:black
    immediate{{Has 'immediate' modifier?}}
    immediate2{{Has 'immediate' modifier?}}
    held{{Was held longer<br />than the threshold?}}

    START -->|on PRESS| immediate
    immediate -->|Yes<br />ENGAGE short| held
    immediate -->|No| held
    held -->|Yes<br />ENGAGE long| SUSTAIN
    held -->|No<br />on RELEASE| immediate2

    immediate2 -->|Yes<br />DISENGAGE short| START
    immediate2 -->|No<br />ENGAGE short<br />DISENGAGE short| START

    SUSTAIN -->|on RELEASE<br />DISENGAGE all| START
    linkStyle 4 color:red
    linkStyle 7 color:red
```

## Double press state diagram
```mermaid
flowchart
    style START fill:green
    style SUSTAIN fill:orange,color:black
    isdouble{{Is a double press?}}
    isimmediate{{Has 'immediate' modifier?}}
    istimeout{{Could the next press<br />be a double press?}}
    istimeout2{{Could the next press<br />be a double press?}}


    START -->|on PRESS| isdouble
    isdouble -->|Yes<br />ENGAGE double| SUSTAIN
    isdouble -->|No| isimmediate

    SUSTAIN -->|on RELEASE<br />DISENGAGE all| START

    isimmediate -->|No<br />ENGAGE single| SUSTAIN
    isimmediate -->|No| istimeout

    istimeout -->|No<br />ENGAGE single| SUSTAIN
    istimeout -->|Yes<br />on RELEASE| istimeout2

    istimeout2 -->|No<br />ENGAGE single<br />DISENGAGE single| START
    istimeout2 -->|Yes| istimeout2
    istimeout2 -->|It was already | START

    linkStyle 3 color:red
    linkStyle 7 color:red
```

