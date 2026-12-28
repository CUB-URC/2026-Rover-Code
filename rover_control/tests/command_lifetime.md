# Receive-side command lifetime audit

This test calls only the in-memory controller. It opens no transport or actuator. It deliberately probes a stronger proposed behavior than the original unit tests on `comms-dev`. The branch that introduces the test is a red reference. Run the candidate patch separately. All deadlines and commands here are numerical fixtures.

From `rover_control`

```sh
out="$(mktemp -d)"
c++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude src/*.cpp tests/test_command_lifetime.cpp -o "$out/audit"
"$out/audit"
```

The test returns nonzero on a violation. The pinned 6888766f implementation failed 19 of 29 assertions. A single event can violate multiple assertions. Some assertions impose deliberately changed requirements, including disabled output after release or timeout and rejection of a partially non-finite request.

## Proposed contract for review

1. Only an explicit valid mode selection followed by a fresh input of that mode may enable output. Clear intent after expiry, mode change, link loss and stop. Link and motion lifetimes are separate. A received command expires after 150 ms by default. The first autonomy sample may take up to 500 ms to arrive while the output stays zero.
2. Reject invalid timestamps, clock rollback and stale sequence numbers, including across a link gap. A software stop is always honored. Releasing it clears intent. Fresh packets received during a stop must never be replayed.
3. Apply the same tests before processing an incoming event and before output. A delayed first tick must not hide a timeout or resurrect the previous request.
4. An input containing a non-finite scalar is invalid in its entirety. Test timeouts at equality. Require explicit mode reselection and new input after expiry, even when the next input arrives before the next controller tick.

## Limits

This is one proposed local cache policy. The current wire cannot prove source-generation time, authenticated origin, boot epoch or a new human grant. A delayed, previously unseen packet can appear locally fresh. The base station can resume sequence numbering on the same endpoint using its persistent reservations. This still leaves session identity unresolved. Testing this file cannot qualify a field command path. Verify physical inhibit, queue drain, selected writer, smoothing, electrical outputs, watchdog independence and stopping with the qualified owners before physical use.

## Candidate results and remaining failure

The proposed receive-side change passes all 29 expectations. The additional CTest `test_receive_properties` checks one million seeded in-memory events. It compares each update with an independent history of accepted mode, source and input. This finite run cannot establish worst-case timing or a physical stopping distance.

Run `python3 tests/test_source_age.py -v` with the standard library. This separate, offline model checks an exclusive deadline against the oldest possible source time. It uses fictitious clock bounds, grants and identities that the current transport does not supply. It also shows how an understated clock error defeats the test. A real receiver would need to obtain independent evidence for the bounds, retire the sequence after consumption, revoke the grant on a reset or stop and recheck the deadline at every use.

With the Python binding built for this revision, run `python3 tests/show_transport_limit.py`. Both 20 ms and 2 s of queue delay can yield an eligible request. The receiver's local expiry alone cannot resolve this counterexample. The source-age model is a design test only. It is not connected to this bridge.

Other limits for review

* The legacy client shapes individual axes and can convert a partially non-finite input into a finite pair before it reaches the receiver. Check raw samples before shaping. The controller can only check what reaches it.
* A startup script can send release, mode and input in succession. A packet sequence cannot demonstrate deliberate operator reauthorization. Acknowledgment, provenance and operator behavior need separate integration tests.
* A 16-bit sequence comparison assumes ordering within half a sequence range. It cannot establish boot identity or disambiguate large gaps. Local and remote stops do not currently have separate authority domains.
* No deadline in this process can stop a stalled downstream publisher, a second writer or an actuator holding a previous command. Keep this candidate off hardware.
