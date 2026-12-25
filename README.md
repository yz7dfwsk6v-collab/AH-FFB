# AH-FFB

![AH-FFB](docs/banner.png)

Force feedback for **Aces High III**, driven only by the flight data the game itself sends out.

AH-FFB is a small free Windows program. It listens to the game's "Output flight data" stream, works out what the air is doing to the aircraft, and sends matching forces to a force feedback stick.

**The one rule: nothing goes into the stick unless the game sent the data for it.**

- **How to use it:** [docs/AH-FFB-user-guide.pdf](docs/AH-FFB-user-guide.pdf)
- **What changed:** [What's new in 1.66](#whats-new-in-166) and the full [CHANGELOG.md](CHANGELOG.md)
- **Hardware and VR setup:** [docs/VR-SETUP.md](docs/VR-SETUP.md)
- **How it works and the evidence (written for 1.65):** [docs/AH-FFB-test-notes.pdf](docs/AH-FFB-test-notes.pdf), with charts from a real test flight. Read it as a record of that flight, not of the real aircraft. On page 4, three rows of the table that compares the dive with the real P-38 cite *Plane & Pilot* magazine and *Vintage Aviation News*. This project does not accept those as sources (see [CONTRIBUTING.md](CONTRIBUTING.md)), so treat those three rows as unverified. The app uses none of them: as the notes say, nobody gave the app a number for the P-38.

## What's new in 1.66

**[Download 1.66](https://github.com/yz7dfwsk6v-collab/AH-FFB/releases/latest)** (21 December 2026). **If you run 1.65, please update.** It can lock the stick at ordinary speeds.

| On 23 recordings, 475 minutes in flight | 1.65 | 1.66 |
|---|---|---|
| Stick locks under 400 mph | 116 | 3 |
| Time spent locked under 400 mph | 644 s | 7 s |

- **Far fewer false locks in a normal turn or climb.** Weak controls well below a speed already proven on this flight no longer count as a lock.
- **Pushing forward can't start a lock.** Only a pull can.
- **Pulling G isn't a lock.** Neither is a nose that is still coming up to your pull.
- **Pull and push no longer get mixed up.** The app needs far more evidence before it changes its mind.
- **Fast dives let go on time.** The lock now ends when both roll and pitch show the controls are back.

**Known limit:** early in a flight, before you have pulled at a higher speed, it can still lock at ordinary speed. If the stick goes
stiff when it shouldn't, Ctrl+Alt+F cuts every force.

Checked by replaying recorded flights. These numbers were corrected on 22 December 2026; the change log says why. A build one small step earlier also flew 25.7 minutes with no false lock. Details and known limits: [CHANGELOG.md](CHANGELOG.md).

## Where the data comes from

Aces High can send its flight data to a UDP port. The format is described by the developer in `flightdata.txt` in the Aces High folder, and in [HiTech's 2020 forum post](https://bbs.hitechcreations.com/smf/index.php/topic,400241.0.html). Motion platforms already use this stream. AH-FFB uses the same data to drive a stick.

The program was first built by capturing the packets and decoding them blind. The developer's description was found afterwards, and it matched on every field.

| Field | Meaning |
|---|---|
| 0 | Format version (hex), currently 30309 |
| 1 | Game clock |
| 2 | SimType: 0 not in flight, 1 plane, 3 chute, 4 gunner, 5 attached, 6 vehicle, 7 boat, 8 object gunner, 9 amphibian. AH-FFB only acts on 1. |
| 3, 4, 5 | Position x, y, z in feet. y is altitude. x and z are always 0. |
| 6, 7, 8 | Velocity, ft/s |
| 9, 10, 11 | Acceleration, ft/s² |
| 12, 13, 14 | Roll, pitch, yaw, degrees |
| 15, 16, 17 | Roll, pitch, yaw rates, deg/s |
| 18, 19, 20 | Roll, pitch, yaw accelerations, deg/s² |

## What you feel

| Effect | Computed from |
|---|---|
| Stick weight | Air density at your altitude and true airspeed |
| G force on the pitch axis | Acceleration along the wing-normal axis |
| Stall buffet | Angle of attack |
| Skid lean | Side acceleration |
| Runway rumble | On-ground state and ground speed |
| Control lock in a fast dive | How much the aircraft answers your pull and your roll, compared with earlier in the same flight |

## What it does on your computer

This is the full list. The source is one file, `ah_ffb.c`, so you can check it.

- **Network:** opens one UDP socket on your own machine (127.0.0.1, port 556 by default) and only receives. It never sends anything and never connects to the internet.
- **Game:** does not read or write game memory. Does not inject anything.
- **Stick:** takes the force feedback stick through Windows DirectInput and plays standard effects on it.
- **Files it writes, all next to the exe:** `ah_ffb.ini` (settings), `ah_ffb.log`, `flights\` (flight recordings and debug traces), `controls_check.txt`.
- **Game settings folder, only when you press a button:**
  - *Check controls* reads the controller maps (`settings\*.jsm`, `*.kmp`) and lists them.
  - *Copy controls to VR* copies each `name.jsm` to `VR_name.jsm` after backing up the old VR maps into a `_vr_backup_...` folder.
- **Registry:** reads one value, the Steam install path, to find the game folder. Writes nothing.
- No installer, no service, no auto-start, no updater, no telemetry.

## Download and verify

Releases are built from this source by GitHub Actions, not on anyone's PC. Each release has `ah_ffb.exe` and `SHA256SUMS.txt`, and the same hash is printed in the public build log for that release.

To check your download in PowerShell:

```powershell
Get-FileHash .\ah_ffb.exe -Algorithm SHA256
```

The result should match `SHA256SUMS.txt`.

The exe is not code-signed, so Windows SmartScreen will warn the first time. Choose **More info**, then **Run anyway**, after you have checked the hash. Or build it yourself (see below).

## Setup

1. In **MOZA Cockpit** (or your stick's software): force feedback mode **DirectInput**. Set the software's own spring, damper, inertia and friction to **0**. Overall strength 100.
2. In **Aces High**: turn on **Output flight data**, address `127.0.0.1`, port `556`. Leave the game's own force feedback **off**.
3. Start `ah_ffb.exe`. Keep your hands off the stick while it stirs once to learn its directions.
4. Fly. The stick is nearly limp on the ground and comes alive as speed builds.

## Settings

Three feels: **Gentle**, **Smooth**, **Full**. Start on Gentle.

| Key | Does |
|---|---|
| Ctrl+Alt+F | All forces off / on, from anywhere |
| Ctrl+Alt+T | Step through the feels (1, 2 or 3 beeps) |
| Ctrl+Alt+M | Drop a marker in the debug trace |

## Hardware and care

- **Tested on one stick only: a MOZA AB9 base.** Other DirectInput force feedback sticks may work. None have been tried.
- **Full** can hold the motors near their maximum in long hard pulls. Sustained high force adds heat and wear on any force feedback base.
- A motor guard tracks a 40 second running load and eases to 65% after a long stretch near full force.
- **The guard is a timer, not a thermometer.** The stick reports no temperature through DirectInput, and the AB9 manual gives a peak torque (12 N·m) but no continuous rating or thermal limit. The guard's numbers are a cautious guess, not a MOZA figure.
- There is no warranty. You run it at your own risk on your own hardware.

## What it cannot do

The stream does not carry these, so the app does not fake them:

- Aircraft type. Every aircraft gets the same model.
- Hits, damage and guns firing.
- Trim, flap and gear positions.
- Airframe load. The stick gets heavy and rough at speed, but it does not know where an airframe will fail. Treat it as feel, not as a gauge.

![What the stream carries today and what more data would unlock](docs/what-more-data-would-unlock.png)

## Other sticks

It talks to the stick through standard DirectInput, so other force feedback sticks may work. None have been tried. If you run it on something else, please open an issue with your stick model, `ah_ffb.log` and one flight file.

## Status

One pilot and one stick, 19 to 22 December 2026. Mostly the P-38L.

- **False locks:** in 475 recorded minutes, 1.65 gives 116 locks under 400 mph and 1.66 gives three. See
  [CHANGELOG.md](CHANGELOG.md).
- **Fast dives:** checked on four recorded P-38L dives. The controls went weak at about Mach 0.67, and 1.66 lets go of the
  lock when they come back.
- **Works, flown many times:** stick weight, G force, stall buffet, skid, runway rumble, and taking the stick back from the
  game on entering the cockpit, VR included.

Known limits are listed in the change log.

## Build it yourself

Needs mingw-w64. On Debian or Ubuntu (WSL works):

```sh
sudo apt install gcc-mingw-w64-x86-64
sh build.sh
```

Your hash may differ from the release if your compiler version differs.

## License

MIT. Not affiliated with HiTech Creations or MOZA.
