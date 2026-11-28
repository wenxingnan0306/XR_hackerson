---
name: quanta-ex001-threaded-release
description: Identify, segment, verify, and place a socket-mounted threaded bulb using the official EX001 client.
---

# Threaded bulb removal on official EX001

1. Read the current instruction and ground the bulb by its relationship to the named socket. Identify the destination independently. Record other bulbs or fixtures to protect. If several mounted bulbs match, get a new view or request clarification. Re-ground the table and both arms whenever the layout changes.
2. Choose the manipulation and observation arms from their actual paths, joint margins, and camera views. Estimate the socket mouth and outward axis from calibrated data. When an offline pre-grasp review is supplied, check its observation version and target identity before using its arm, pose, and clearance results. Confirm the grasp center, pads, and both arms' clearances through approach, rotation, retreat, and transport. A nominal TCP and a usable gripper opening do not establish a grasp on this bulb.
3. Use `preview_vla` for a short WALL-X free-space pre-grasp proposal from the current observation. Keep the preview's observation version and log index in the trace. The preview checks the protocol and sends zero action frames. Before considering execution, review reachability, clearance, and the observation arm separately. The standard official `vla_act` in a normal session generates and dispatches a new block.
4. Use an available, calibrated threaded-turn capability for contact. Rotate about the socket axis using the measured direction and nominal axial advance. At each stopped segment, compare the same bulb and socket in fresh captures. A tracked bulb marking can verify angular progress. If the marker is hidden, bounded axial rise and independently observed engagement can guide the next step without establishing an angle or a turn count. Conflicting motion evidence leaves the segment unresolved. End-effector rotation and client receipts are observations of other parts of the system.
5. Before opening for a regrasp, verify that the bulb is still retained by the socket and that the arm has stopped. Open and clear the complete finger sweep before resetting the wrist. Re-observe the bulb and grasp at its current height. When evidence of retention is ambiguous, maintain the grip and resolve the ambiguity first.
6. Keep the grip through a separate, bounded trial lift. Confirm that the same bulb moves with the gripper, the lowest thread clears the socket mouth by more than measurement uncertainty, and the socket stays fixed. If needed, obtain a clearer view while the holding arm stays stationary and the observation arm has a verified path. For carry and lowering, check the swept geometry of both arms and of the held bulb against the measured tray and scene. Before opening, confirm tray support or verify a near-floor release with the measured gap and projected footprint from the current capture. Use a gap limit established for this bulb, tray and orientation. After opening, observe actual containment and confirm stability after the fingers clear.
7. A pause request prevents scheduling new steps. The client may still be completing a dispatched block. Before a judged interruption, confirm that the open fingers are clear, the socket supports the bulb, the arm has stopped and the queue is empty. Resume after operator clearance from fresh observations that establish current engagement and location. After an ambiguous in-flight outcome, report the unresolved state.

The standard EX001 relative-move tool only translates, and the E27 planners in
`e27_offline.py` and `e27_workflow.py` produce offline candidates. When the
session lacks a validated contact capability, report the missing prerequisite
instead of approximating a twist with translations or chaining unreviewed model
chunks. Use the timer from the first arm motion and preserve physical evidence
for every condition in the requested instruction.
