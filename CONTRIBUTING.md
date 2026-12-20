# How this project is run

Three rules. They apply to every change and every release, including the maintainer's own.

## 1. The one rule: what may move the stick

Nothing goes into the stick unless the game sends the data for it.

**Release builds**

- A force may depend only on the flight data stream and on the stick's own position. Quantities worked out from the stream itself (airspeed, G, angle of attack, Mach, the control lock) count.
- Nothing that leans on outside numbers may move the stick: no wiki or manual tables, no calibration flights, no loadout or fuel profiles, no counting of the pilot's button presses, no estimates of things the game does not send (weight, fuel, flaps, trim, damage).

**Developer builds**

- Estimates and experiments live here. They are logged and shown, and marked as estimates. They do not move the stick.
- Developer builds are labelled as such in the window, the log and the file name, come from their own branch, and are never published as a release.

**Promotion**

An estimate moves into a release only when the game itself starts sending that value.

## 2. Sources

Anything this project publishes about a real aircraft, or about how the game behaves, has to be checkable by a reader.

**Accepted**

- Primary documents: pilot's flight operating instructions, manufacturer and service reports, NACA / NASA technical reports, official test reports. Cite the document, and the section, paragraph or figure.
- The game developer's own documentation (for example `flightdata.txt` and the developer's wiki), for what the game does.
- This project's own recorded flight data, with the flight file named and the method stated.

**Not accepted as evidence**

- Magazines, news articles, hobby and specification websites, forum posts, videos, encyclopedias.
- Anything recalled from memory without a document behind it.

These can point the way to a primary document. They are not cited as proof.

**When no primary source is found**

Say so in plain words next to the claim ("no primary source found yet"). Do not fill the gap with a weaker source.

**Arithmetic**

Any figure worked out here (a conversion, a rate, a weight) is marked as our own arithmetic, with the inputs shown.

**Like for like**

When a game figure is set beside a real one, state the conditions of both (weight, power, flaps, indicated or true airspeed). If they differ, say the comparison is not exact.

## 3. Releases

Nothing goes to `main`, and nothing is released, until every line is done:

1. The problem or proposal is written up as an issue.
2. The change is on its own branch, with a pull request that links the issue.
3. The build has been replayed against the recorded flights, including the reference compression dive, and the results are in the pull request.
4. It has been flown: one normal sortie and one fast dive, with the log checked.
5. README and user guide match the new version.
6. Known problems in the previous release are noted on that release.
7. The release is built by the GitHub workflow from the merged commit, and its SHA-256 is published.

A fix and a new feature do not share a pull request.

## Privacy

No names, employers, locations or computer paths in issues, commits, logs or documents. Flight files and logs attached to issues should be checked for paths first.
