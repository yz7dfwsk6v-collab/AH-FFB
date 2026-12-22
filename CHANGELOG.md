# Change log

Newest first. "Replayed" means recorded flights played back through the code. "Flown" means a real flight on the author's rig.

## 1.66 (21 December 2026)

**In short:** 1.65 often locked the stick when it shouldn't. All 23 usable recordings (475 minutes in flight, 19 to 22 December)
replayed through both versions give 116 locks under 400 mph on 1.65, 644 seconds in all. On 1.66 there are three, 7 seconds
in all. They are listed under known limits.

**How a lock is counted:** the aircraft is off the ground and the app reads less than 45% of normal elevator authority, which
is where it starts to lock the stick. A lock counts as under 400 mph if it never reached 400.

**Corrected 22 December 2026.** These notes first gave 60 locks and 586 seconds on 1.65 against one lock and 0.3 seconds on 1.66,
from seven chosen recordings. The 586 seconds could not be reproduced, and a recording with a false lock on 1.66 was not among
the seven. The figures here replace them. The program has not changed.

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
| 19 Dec 2026, 505 mph | 0 to 22.6 s | 1.9 to 27.8 s, plus a short one | 1.9 to 22.7 s |
| 21 Dec 2026, 497 mph | 0 to 8.9 s | 2.2 to 22.4 s, plus two short ones | 2.2 to 9.0 s, plus a short one |

### Not changed

Stick weight, G force, stall buffet, skid, runway rumble, the three feels and the motor guard.

### Known limits

- **It can still lock at ordinary speed early in a flight.** Until the aircraft has answered a pull at a clearly higher speed on
  this flight, the app has nothing to compare weak controls with. It happened on 22 December 2026 in a P-47 at about 235 mph:
  the stick went to about 95% weight for 5 seconds. That was a developer build, and 1.66 does the same on replay.
- The other two locks under 400 mph on 1.66: 2 seconds at about 130 mph on 19 December, and 0.4 seconds just before a crash.
- The lock can start about 2 seconds late, because the app has to see a pull go unanswered first.
- It needs some side stick during a dive to judge roll. Without it, the lock is timed on pitch alone.
- If the elevator is really shot off, the stick may keep its normal feel instead of going slack.
- The fast-dive timing comes from one aircraft, the P-38L.
- Sometimes the game weakens all controls for 10 seconds at ordinary speed. The cause is not known (#17).
- "On ground" can be wrong in slow, level flight (#6). "Hard impact" in the logbook can be wrong (#12).

## 1.65 (19 December 2026)

First public release. **Known problem:** false stick locks at ordinary speeds. Use 1.66.
