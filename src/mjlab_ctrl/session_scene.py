"""Scene adjustments shared by session recording and replay."""


def attach_user_eye(spec) -> bool:
    """Replace the obsolete mocap camera with an eye on the articulated guest.

    Camera coordinates follow guest_human.xml: +X is forward and +Z is up.
    The lens sits just ahead of the eyes, outside the head geometry. Parenting
    to the head makes recorded root motion AND neck yaw/pitch drive the view.
    Keep the public camera name so viewer key 3 and --camera user_eye agree.
    """
    head = spec.body("guest_h_head_b")
    if head is None:
        return False
    old = spec.camera("user_eye")
    fovy = float(old.fovy) if old is not None else 70.0
    if old is not None:
        spec.delete(old)
    head.add_camera(name="user_eye", pos=[0.12, 0.0, 0.1144],
                    quat=[0.5, 0.5, -0.5, -0.5], fovy=fovy)
    return True
