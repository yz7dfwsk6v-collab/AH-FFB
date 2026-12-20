# How this project is run

Two rules. They apply to every change and every release, including the maintainer's own.

## 1. Sources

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

## 2. Releases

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
