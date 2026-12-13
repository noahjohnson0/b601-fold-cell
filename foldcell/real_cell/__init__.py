"""The two-arm cell: two Seeed reBot Arm B601-DM arms side by side on two breadboards, built from
Seeed's own description (`scripts/setup/fetch_b601.py` fetches it at a pinned revision).

    b601          one arm: Seeed's MJCF plus the drive model (Damiao MIT-mode PD), the gripper, the
                  cloth-facing pads and envelope boxes; `Kin` (fk, jac, ik, gravity) on that model
    layout        where everything sits in the cell (bases, folding surface, mast and wrist cameras)
    scene         the MuJoCo scene the arms are attached to, and the cell's static geometry
    fixtures      everything in the cell that is not an arm, from the placed meshes in cad/
    cameras       the mast and wrist cameras, rendered the way a policy would see them
    build_guide   the assembly manual as a step model; guide_export writes it for the headset
"""
