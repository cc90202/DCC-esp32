# Z21 multi-client (issue #46)

The station accepts up to ten client hosts regardless of the twelve-locomotive
scheduler capacity. It uses the Roco takeover model. An accepted drive or
function command immediately takes control of its locomotive, and the previous
controller can take it back by sending another command. The speed and direction
are preserved during a function-only takeover. Queries and emergency stops
leave the owner unchanged.

The independent lease watchdog protects track power. All admitted hosts share
one lease epoch. The network task separately tracks the session responsible for
each scheduler address. At 70 seconds of inactivity or on LAN_LOGOFF, the
departing session's locomotives receive addressed emergency stops. The last
departure cuts the bridge. A scheduler mutation with an uncertain result or an emergency stop without
a confirmed stop or slot absence disables track power. An emergency stop
remains available even when the client table is full. Partial logoff limits
the independent watchdog to the remaining clients’ latest observation. The
watchdog also trips an active lease if the network task makes no progress for
five seconds.

The client key is the source IP. The latest source port receives direct and
unsolicited messages. This preserves the mobile port rotation observed on
Rev-B. Safety commands update the reply port of a registered host without extending
its inactivity deadline or admitting a new host. Two applications sharing an
IP also share a session, subscriptions, broadcast flags and locomotive responsibility. A new session generation after
expiry or logoff prevents an old ownership reference from matching the
returning host.

Each session has at most 16 FIFO locomotive subscriptions. Flag 0x00000001
enables subscribed locomotive changes, 0x00010000 enables all locomotive
changes, and 0x00000100 enables system-state broadcasts. Until a client sets its
flags, subscribed changes and system state are enabled. Power and short-circuit
status reach every admitted host. Pending locomotive notifications are
coalesced by address and served in round-robin order. Pending notifications
retain final snapshots even if a stopped slot is reused. Each client can
hold 28 snapshots (16 subscriptions plus 12 scheduler slots). After a new
powered interval, the network refreshes known states from the scheduler,
including the zero speeds established by the power-on fence. Drive and
function requests carry the power generation observed when their UDP
datagram was received. The scheduler rejects them if power is off or its
generation has changed. Direct replies
retain their original semantics. The LAN encoder keeps the X-BUS-specific busy bit clear.

An explicit locomotive emergency stop or an emergency speed code is processed
as a safety command. Ordinary speed zero still takes responsibility. POM
remains single-flight. A departed session's queued POM work and old replies
are discarded. POM jobs are bound to the generation of the physical powered
interval. A power cut invalidates previous admissions even when a lease epoch
is reused. The network, POM actor and scheduler check the generation before
starting or accepting work. The original actor attempt still releases its
refresh slot normally.

## Rev-B acceptance

Use the merged optimization baseline and the same decoder, DCC-A build setting
and measurement setup for both builds.

| Scenario | Expected |
| --- | --- |
| A drives 4 and 6, B drives 5 | Each train responds independently. |
| A and B follow 4, B changes F0 while 4 is moving | Both see the new function. Speed and direction stay unchanged. B becomes the responsible session. A can take it back with a drive command. |
| B takes 4 again, A disconnects | At expiry only 6 stops. B's 4 and 5 keep driving. |
| Last host disappears or sends LAN_LOGOFF | Track power is cut. Returning clients must request GO. |
| C requests emergency stop, including with a full client table | STOP works and does not transfer locomotive responsibility. |
| Client repeats with a new UDP source port | Session remains active and updates reach the new port. |
| JMRI requests all locomotive changes, apps use subscriptions | Each receives its requested changes and track status. |
| POM with another throttle active, followed by fault/OTA and recovery | Existing POM admission and power interlock work. Queued work from a departed session or previous power generation does not execute. |
| Scheduler returns Expired for an addressed E-STOP | Bridge is disabled immediately through the fail-safe. An expired ordinary drive is refused without a global stop. |
| Partial logoff followed by a network stall | Stop no later than the remaining lease deadline or five seconds without network progress. |
| At 12 moving slots, stop 4 and replace it with 13 before notification flush | Subscribers to 4 receive its final stopped state. |
| Two clients observe a moving loco, then STOP and GO | The scheduler-confirmed zero speed is broadcast after the power-on fence. |
| STOP, GO and DRIVE in one datagram | The old-generation drive cannot restart a locomotive. A fresh drive after GO works. |
| 1, 2, 5 and 10 client hosts; 1, 6 and 12 moving locos | Compare CPU, RTT, reply loss, RAM and RMT/RailCom timing. Reject the eleventh client and excess moving addresses. |

### Bench results (Rev-B, 1.2.8 with DCC-A)

The Z21 app and JMRI PanelPro 5.16 configured for the Z21 connection passed
bidirectional takeover of address 3, F0 synchronization, independent drive of
addresses 3 and 4, partial disconnect, last-client power cut, and STOP/GO.
The ordinary PanelPro throttle showed a feedback loop alternating 28 and 128
speed step commands even with only one client. To reproduce the bench tests,
close ordinary JMRI throttles and run the [JMRI test throttle](../../tools/jmri_z21_throttle.py)
from Scripting > Run Script. It uses the Z21 driver and updates its display
without sending commands on incoming state changes. Select address 3 or 4,
then choose 128 speed steps. The operator controls track power separately.

The PC capture also showed a zero-speed drive followed by LAN_LOGOFF during
shutdown. Unexpected link loss, maximum concurrent client load and POM with
two active hosts remain to be tested on hardware.

Capture actual mobile port, broadcast flags, keepalive and LAN_LOGOFF behavior
when selecting a loco, switching apps, locking the phone and closing it. The
first implementation uses explicit logoff immediately and the planned 70 s
inactivity timeout. Confirm these choices on the physical station.

Protocol reference: Z21 LAN protocol v1.13, sections 1.1, 2.2, 2.16, 4.1–4.5.
Roco takeover behavior is described in the Z21 operating manual, section 2.1.
