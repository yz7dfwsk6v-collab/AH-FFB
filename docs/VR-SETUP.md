# Hardware and VR setup

What the author flies with, and the settings that made VR smooth. One rig, one pilot. Your results may differ.

## What you need

| | |
| --- | --- |
| Needed | Windows, Aces High III, and a DirectInput force feedback stick |
| Tested stick | MOZA AB9 base. No other stick has been tried. |
| Optional | Throttle, pedals and a VR headset. AH-FFB does not use them. The game reads them itself. |

## What it is flown with

| Part | Job | Does AH-FFB drive it? |
| --- | --- | --- |
| MOZA AB9 base with MHG grip | Stick | Yes, all the forces |
| MOZA MTQ throttle panel | Throttles, trim dials, switches | No. Mapped in the game. |
| Thrustmaster TPR pedals | Rudder | No. Mapped in the game. |
| Meta Quest 3 over a Link cable | VR | No |

All of them run side by side with AH-FFB. The *Check controls* button lists what the game has on each one, for monitor and VR.

## Quest settings that helped

The game used to freeze when a Quest controller moved, was put down or fell. These settings are in the headset's own menu,
**not** in the Link menu. Leave Link first, then open Quick controls and Settings.

| Setting | Set to | Why |
| --- | --- | --- |
| Automatically switch between controllers and hands | Off | Putting a controller down makes the headset swap to hands |
| Show virtual hands | Off | No stray hands or pointer |
| Hand and body tracking | Off, if you only use controllers | Nothing left to swap to |
| Meta button | Long press | A bump doesn't open the menu |

Meta's steps for hand tracking:
[Learn about Hand and Body Tracking](https://www.meta.com/help/quest/articles/headsets-and-accessories/controllers-and-hand-tracking/hand-tracking/).

**Result, one evening, two flights:** the pilot reports it much smoother, with the hands sitting on the stick and throttle.
Short stalls of 0.4 to 1 second still happen now and then.

## Still open

- **Voice.** On one flight the game stalled for 1.06 s as the talk button went down and 0.72 s as it was let go. Not solved.
  The headset microphone is a suspect.
- **Graphics driver.** Meta's Link app has shown this warning on the author's PC: "Your NVIDIA graphics driver has a known bug
  which causes Meta Horizon Link to freeze-up during gameplay. Please roll back to version 591.86 or earlier." If you see
  freezes, check for that banner first.
