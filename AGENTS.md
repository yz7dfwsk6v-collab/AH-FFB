# Working rules for AI assistants on this project

Read this before doing anything in this repository. It applies to every AI assistant and every session, whatever tool it runs in. `CONTRIBUTING.md` has the full project rules; where the two differ, `CONTRIBUTING.md` wins.

## 1. Check before you state

Everything here is built on research, and research means documented findings and documented writings.

- Before saying what something is, look at its source: the code, the game developer's own documentation (`flightdata.txt`), a primary document, or this project's recorded flight data.
- A label is not evidence. A column header, a log line or a variable name says what someone called a thing, not what it is. Check the field itself.
- Memory is not evidence. If you have not checked, say "unchecked" next to the claim.
- The internet is untrusted. Magazines, hobby and specification sites, forums, videos and encyclopedias are not sources. They may point to a primary document; they are never cited as proof.
- When no primary source is found, say so in plain words. Do not fill the gap with a weaker one.
- When the pilot reports something and the data disagrees, show the data and say so. Do not agree to be agreeable, and do not overrule the pilot without evidence.

Worked example (19 Dec 2026): the app logs `Plane ID 30309`. Field 0 of the stream is the format version, as the README table already said. An assistant read the label, did not check the field, and stated that the game sends a plane ID. It does not. See issue 8.

## 2. The game is the reference

This project shows that the stick is faithful to what the game sends. It does not grade the game. Period documents are used to understand what a sensation means in the real aircraft. Where the game and a document differ, note both with their conditions, draw no verdict, and follow the game.

## 3. The one rule

Nothing moves the stick unless the game sends the data for it. A release build may use only the flight data stream, quantities worked out from that stream, and the stick's own position. Estimates, outside tables and experiments are developer build only, logged and marked as estimates. An estimate moves into a release only when the game itself starts sending that value.

## 4. Release discipline

Issue, then branch, then pull request, then replayed against the recorded flights, then flown, then merge. Nothing goes straight to `main`. A fix and a new feature do not share a pull request. Findings are written down before fixes are built. This is a summary: the full checklist, including docs, the note on the previous release and the published SHA-256, is in `CONTRIBUTING.md`.

Before anything is written to `main`, the claims in it are checked by a reviewer that did not write them.

State plainly what has and has not been tested. "Compiles" is not "runs". "Replayed" is not "flown".

## 5. Privacy

The repository is public. Only the callsign and the GitHub handle appear. No names, employers, locations or computer paths in issues, commits, logs or documents.

## 6. How to talk

Short and plain. Lead with the answer. The maintainer asks "why" when more detail is wanted.
