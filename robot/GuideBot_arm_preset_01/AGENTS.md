Read README.md first. This is an isolated fixed-elevator-call experiment.
Preserve all GuideBot 02/05 sources, shared navigation modules, native motion builds and assets.
Camera capture and visual-reference diagnostics are implemented. A separate manually initiated
right-elbow smoke test was added on 2026-12-08 after user requested arm testing.
Read docs/AUTO_VISUAL_ELEVATOR.md first, then the manual ELEVATOR_TEST_WORKBENCH.md and RIGHT_ARM_TEST.md.
An automatic visual coordinator and calibrated native adapter are implemented as an unvalidated experiment.
Do not claim physical automatic pressing works before the actual data/calibration and field validation exist.
Do not describe this prototype as autonomous elevator pressing or enable movement from pixel errors.
Robot is currently in a lab, not the target competition elevator. Actual target images, reachability,
button height and contact behavior are not established. Lab and competition references stay distinct.
Do not start robot motion/teaching or guide tours without explicit operator initiation.
All new action assets must be isolated, never overwrite the existing guide catalog or accepted motions.
