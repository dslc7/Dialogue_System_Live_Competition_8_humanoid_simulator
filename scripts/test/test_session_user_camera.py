"""Check user POV follows the recorded body and neck, without a GPU."""
import math
from pathlib import Path
import sys
import unittest

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/mjlab_ctrl"))
from session_scene import attach_user_eye


class UserCameraTests(unittest.TestCase):
    def setUp(self):
        self.spec = mujoco.MjSpec.from_string('''<mujoco><worldbody>
          <body name="user" mocap="true" pos="1.8 0 .65">
            <camera name="user_eye" pos=".14 0 1.4" fovy="70"/>
          </body></worldbody></mujoco>''')

    def build(self):
        human = mujoco.MjSpec.from_file(str(ROOT / "src/user_avatar/guest_human.xml"))
        self.spec.worldbody.add_frame().attach_body(human.worldbody.first_body(), "guest_", "")
        self.assertTrue(attach_user_eye(self.spec))
        model = self.spec.compile()
        return model, mujoco.MjData(model)

    def test_translation_and_body_rotation(self):
        m, d = self.build()
        c = m.camera("user_eye").id
        mujoco.mj_forward(m, d)
        before = d.cam_xpos[c].copy()
        delta = np.array([3., -2., .1])
        d.qpos[:3] += delta
        mujoco.mj_forward(m, d)
        np.testing.assert_allclose(d.cam_xpos[c], before + delta)
        np.testing.assert_allclose(-d.cam_xmat[c].reshape(3, 3)[:, 2], [1, 0, 0], atol=1e-12)
        d.qpos[3:7] = [math.sqrt(.5), 0, 0, math.sqrt(.5)]
        mujoco.mj_forward(m, d)
        np.testing.assert_allclose(-d.cam_xmat[c].reshape(3, 3)[:, 2], [0, 1, 0], atol=1e-12)

    def test_neck_yaw_and_pitch_move_view_without_body_motion(self):
        m, d = self.build()
        c = m.camera("user_eye").id
        mujoco.mj_forward(m, d)
        root = d.qpos[:7].copy()
        for joint in ("neck_yaw", "neck"):
            with self.subTest(joint=joint):
                before = d.cam_xmat[c].copy()
                d.qpos[m.joint("guest_" + joint).qposadr[0]] = .4
                mujoco.mj_forward(m, d)
                self.assertGreater(np.linalg.norm(d.cam_xmat[c] - before), .3)
                np.testing.assert_array_equal(d.qpos[:7], root)
                head = m.body("guest_h_head_b").id
                np.testing.assert_allclose(-d.cam_xmat[c].reshape(3, 3)[:, 2],
                                           d.xmat[head].reshape(3, 3)[:, 0], atol=1e-12)

    def test_scene_without_guest_keeps_existing_camera(self):
        self.assertFalse(attach_user_eye(self.spec))
        m = self.spec.compile()
        self.assertEqual(m.body(int(m.cam_bodyid[m.camera("user_eye").id])).name, "user")

    def test_recording_and_replay_use_guest_head(self):
        import session_replay
        from session_video import StateMirror, _default_scene
        m, _, _, _ = session_replay.build_scene()
        self.assertEqual(m.body(int(m.cam_bodyid[m.camera("user_eye").id])).name, "guest_h_head_b")
        mirror = StateMirror(_default_scene(), 65520, 65521)
        try:
            m = mirror.m
            self.assertEqual(m.body(int(m.cam_bodyid[m.camera("user_eye").id])).name, "guest_h_head_b")
        finally:
            mirror.sub.close(linger=0)
            mirror.gsub.close(linger=0)
            mirror.psock.close()


if __name__ == "__main__":
    unittest.main()
