# Test40 fault history

## Reading the card

Last fault shows F and the stop number, then P and the phase. Cause identifies the fault or specific interference. Recovery records the selected action. The separate Bridge field is the current state. None means no record, N/A means legacy B1 firmware, and Unknown means Test39 recorded the stop without the action.

| Fault | Meaning |
| --- | --- |
| F1 | Address in use |
| F2 | Bus interference. Cause identifies duplicate reply, discovery, overlap, unexpected response, receive window reset or echo mismatch. |
| F3 | Reply timeout |
| F4 | Refused |
| F5 | Invalid row |
| F6 | Transport error |
| F7 | Divergent readback |
| F8 | Deadline expired |
| F9 | Radio lost |

P0 idle, P1 queued, P2 notification, P3 mode due, P4 mode sent, P5 waiting to verify, P6 verifying, P7 done.

Backoff means the firmware took a listen-only wait. Watch marks a transient fault under observation. Locked marks a stop excluded from automatic restart. 5m reset means the board committed a guarded restart after at least five minutes. Only Ready indicates current control eligibility.

The live record updates on each stop. Persistence uses existing safe storage windows on a rate-limited stop save or guarded restart. A subsequent reboot can show an older record if a stop was not saved. The record contains no requested values. Test40 appends four hex digits to the existing snapshot and uses prefix B2. The Plus driver still accepts B1.
