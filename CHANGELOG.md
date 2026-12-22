# Change log

Newest first. "Replayed" means recorded flights played back through the code. "Flown" means a real flight on the author's rig.

## 1.66 (21 December 2026)

**In short:** 1.65 often locked the stick when it shouldn't. Seven recordings (309 minutes in flight) replayed through both
versions give 60 lock readings under 400 mph on 1.65, 586 seconds in all. On 1.66 there is one, 0.3 seconds long, just before
a crash.

**Flown and replayed:** a build one small step earlier flew a 25.7 minute sortie with no false lock. This exact version, and the
fast-dive timing below, have been checked on recorded flights only.

### Fixed

- **False lock at ordinary speeds (#1).** The app could decide wrongly which way is "pull". It now waits for more speed,
  allows for the aircraft's delay, and needs five times the evidence to reverse the usual direction.
- **Lock while pushing.** Only a pull is measured now, so holding the stick forward against trim no longer counts.
- **Lock while the aircraft is clearly answering.** A pull that makes G, or a wing already at a high angle, is not a lock.
- **Weak controls at ordinary speed (#11, #17).** The app remembers the fastest Mach on this flight at which the aircraft
  answered a pull. Well below that, weak controls no longer stiffen the stick.
- **Late answers.** If the nose is still coming up to the pull, the app waits.
- **Lock letting go at the wrong time.** In fast dives the game weakens roll and pitch together. The app now watches both, so
  a jump in G by itself (a dive brake does this) no longer ends the lock, and the lock no longer hangs on after the
  controls are back.

| Fast dive | Controls weak, from the recording | 1.65 lock | 1.66 lock |
| --- | --- | --- | --- |
| 19 Dec 2026, 505 mph | 0 to 22.6 s | 1.9 to 27.2 s | 1.9 to 22.5 s |
| 21 Dec 2026, 497 mph | 0 to 8.9 s | 2.2 to 17.5 s, plus two short ones | 2.2 to 8.9 s |

### Not changed

Stick weight, G force, stall buffet, skid, runway rumble, the three feels and the motor guard.

### Known limits

- The lock can start about 2 seconds late, because the app has to see a pull go unanswered first.
- It needs some side stick during a dive to judge roll. Without it, the lock is timed on pitch alone.
- If the elevator is really shot off, the stick may keep its normal feel instead of going slack.
- The fast-dive timing comes from one aircraft, the P-38L.
- Sometimes the game weakens all controls for 10 seconds at ordinary speed. The cause is not known (#17).
- "On ground" can be wrong in slow, level flight (#6). "Hard impact" in the logbook can be wrong (#12).

## 1.65 (19 December 2026)

First public release. **Known problem:** false stick locks at ordinary speeds. Use 1.66.
