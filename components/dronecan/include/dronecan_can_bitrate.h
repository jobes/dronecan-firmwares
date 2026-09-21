#pragma once

/* The arbitration bit rate of the bus, found by the node itself.
 *
 * A node that has no node id yet cannot be talked to, so nobody can tell it to use another rate:
 * if the bus runs at a different rate than the one its FDCAN was initialized with, its allocation
 * requests are noise to every other node and their frames are noise to it. The node is the only
 * one that can find out, and it has everything it needs for that - its own attempt to be heard.
 *
 * The module sweeps DRONECAN_CAN_BITRATE_CANDIDATES_KBPS, starting with the rate the parameter
 * below holds, and programs each one through the port's set_bitrate(). A candidate is proven as
 * soon as the bus answers at that rate: a frame was received, or a frame the node sent was
 * acknowledged (a frame nobody acknowledges never completes, it drives the error counters into
 * bus-off instead). From then on the rate is never changed again. The DNA client keeps its own
 * request schedule throughout, so every attempt window holds at least one request and its answer;
 * a rate that gets no answer at all is not the bus.
 *
 * The rate that worked is written to the store and comes back as the parameter's value on the
 * next boot, which is what makes a reboot fast. That parameter is `can_arbitration_bitrate_kbps`
 * and it is read only: a client sees which rate the node runs at, but cannot set it, so a user and
 * the node can never fight over the same value. A user who wants a fixed rate uses a node with a
 * fixed node id, where this module is compiled out; a user who wants the search to start over uses
 * the ERASE opcode.
 *
 * A node with a fixed node id (DRONECAN_NODE_ID != 0) has no allocation to prove a rate with, so
 * it is a manual node with a manual rate: the module compiles out and what the port's init
 * programmed is what the node runs at. A build without the parameter service still sweeps, it
 * just cannot remember the result or report it. */

/* Called by the firmware before dronecan_init(), the way the firmware's parameter tables are: it
 * resets the module (a second install does not inherit a rate) and appends the parameter to the
 * registry. */
void dronecan_can_bitrate_install(void);

/* Called by the core once per dronecan_spin_once(). No-op in a build the module is compiled out
 * of. */
void dronecan_can_bitrate_spin(void);
