# DCC-A locomotive identification

Open [the local gallery](icone.html) in a browser with [tn218.js](tn218.js)
in the same directory. The simulated E.656 shows an example mapping. The
decoder on the track supplies the actual function numbers and symbol IDs.

The artwork covers the railway entries 0–127 and 192–206 of
[TN-218 §3](../TN-218.pdf#page=7). Entry 0 is the generic F. The OLED
skips unspecified, unsupported and text entries. Each 24 × 24 monochrome
glyph occupies 72 bytes in row order, leftmost pixel in the high bit.
The packed file uses 10,296 bytes. Node is only needed to regenerate or
verify it after editing the gallery.

```sh
node docs/specs/dcc-a-survey/build-icons.cjs
node docs/specs/dcc-a-survey/build-icons.cjs --check
```

## Firmware behaviour

The experimental `dcc-a` feature uses [RCN-218 §§3.3, 3.4, 4.3, 5.1, 5.4 and 5.6](https://normen.railcommunity.de/RCN-218.pdf).
The compatibility probe still runs first. The station checks ShortInfo
byte 3 bit 5 and byte 4 bits 2 and 4, then waits for assignment confirmation.
It selects the decoder by UID and reads only the advertised spaces. A newer
registration can interrupt the read. The station reselects before resuming.
Safety packets and programming keep their priority. The scheduler leaves
a turn between metadata packets for driving or refresh.

A single 256-byte buffer holds one data space at a time. CRC, continuation
headers and zero padding are checked before accepting the payload. On a
failed transfer the station restarts that space once. A missing space leaves
the assigned address and any other successfully read space usable.

The display takes the first eight supported, distinct function keys in
decoder order. Identification lasts two seconds, followed by up to two
pages of four keys for two seconds each. Non-ASCII characters appear as
question marks in the display font. When several locomotives arrive in
quick succession the newest summary takes the screen. A stop, fault or
system message cancels the overlay. A new announcement invalidates the web registration. A fresh confirmed
registration reads advertised metadata again.

## Bench validation for issue #81

Hardware validation on the ordered Tams LD-G-43 is pending. Preserve its
original settings and record its firmware revision and factory mapping.

1. Build with `cargo build-esp-release --features dcc-a`. Confirm that
   the compatibility probe passes before the first invitation.
2. Observe ShortInfo, assignment and the reads of advertised spaces.
   Compare the eight name bytes and the function/icon pairs with the OLED.
   An empty factory mapping is a valid result. Use a decoder with a known
   non-empty mapping for the end-to-end icon check.
3. Drive a second locomotive during the transfer and verify that speed
   commands remain responsive. Check the return to normal status within
   six seconds and immediate interruption by an emergency stop.
4. Verify duplicate suppression within a session and a fresh read after
   cycling track power. Test a decoder without block support as a control.


## Preventive write check for issue #95

With the track powered and the decoder registered, select the locomotive in
the web page and press **Verifica scrittura**. The scheduler requires the
compatibility probe, a currently assigned UID and a successful fresh read
of data space 4 (an empty icon block is valid). It sends SELECT WriteBlock
with a nonzero announced size and accepts only a full RailCom acknowledgement.
SET_DATA_END closes the incomplete transfer; the expected reply reports
zero received bytes. No SET_DATA is sent.

Bench validation remains outstanding. Record the original icon block and
CV settings. Verify positive, NACK, silence, disconnected-decoder and
mixed DCC/DCC-A outcomes. Reread the block and verify it is unchanged.
The actual write operation will repeat all admission checks independently.

The largest packet is now 13 bytes. Its RMT tail occupies 118 entries;
the 20-entry preamble and two cutout entries occupy a total of 140 of 144
entries. The two shared packet slots and idle buffer require 216 additional
bytes. Future 15-byte SET_DATA packets will require a separate RMT layout
review.
