# Mission

Goal: build verifiable RGB-led visual-servo grasping for Aurora930.

Current control policy:

```text
RGB object + gripper/fingertip reference
→ image error
→ measured hardware state
→ bounded high-position step
→ new RGB + new hardware state
→ convergence check
→ clearance verification
→ only then descent/close/grasp
```

RGB is primary for high-position alignment. Depth is auxiliary. Missing depth
or missing clearance evidence forbids descent.

Current archived RGB proxy:

```text
object center ≈ (407.59, 262.44) px
fingertip proxy midpoint ≈ (393.95, 390.14) px
proxy error ≈ (+13.65, -127.70) px
```

This is a clipped tracking proxy, not contact-center, grasp-center, or gap
truth. It cannot authorize motion.

## Hard prohibitions

- Do not use image center as grasp center.
- Do not use target cache, FK, command target, or `joint_states` cache as fresh
  hardware measurement.
- Do not use historical successful grasp as current visual reference.
- Do not descend when depth/clearance evidence is missing.
- Do not retry uncertain serial writes, CRC errors, timeouts, or storage errors.
- Do not run vendor Owner beside external Owner.
- Do not auto-resume, blind reverse, home, close gripper, or rotate wrist.
