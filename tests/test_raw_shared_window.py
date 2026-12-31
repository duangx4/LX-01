import unittest

from simulation.webots.mecanum.raw_window import MotionWindow


class SharedWindowTest(unittest.TestCase):
    def setUp(self):
        self.tracker = MotionWindow(reuse_window=True)
        # Three observed entries into a stationary phase give two completed
        # measured 10 s dwells and a current, bounded, active window.
        for n in range(290):
            t = n/10
            pos = .01*(n%120) if n%120<20 else 0.
            self.tracker.observe(t,(pos,0.))
        self.origin=self.tracker.known_window
        self.assertIsNotNone(self.origin)

    def test_new_target_needs_fresh_still_frames_and_original_deadline(self):
        self.tracker.start_target(same_carrier=True)
        for i in range(3):
            self.tracker.observe(29.+i*.1,(.09,.12))
            self.assertIsNone(self.tracker.permit(29.+i*.1,required_s=.4))
        self.tracker.observe(29.31,(.09,.12))
        permitted=self.tracker.permit(29.31,required_s=.4)
        self.assertEqual(permitted["deadline_s"],self.origin[1])
        self.assertEqual(len(permitted["target_frame_times_s"]),4)
        self.assertIsNone(self.tracker.permit(self.origin[1],required_s=.001))

    def test_motion_or_a_different_carrier_revokes_saved_window(self):
        self.tracker.start_target(same_carrier=True)
        self.tracker.observe(29.,(.1,0.))
        self.tracker.observe(29.1,(.103,0.))
        self.assertIsNone(self.tracker.known_window)
        self.tracker.known_window=self.origin
        self.tracker.start_target(same_carrier=False)
        self.assertIsNone(self.tracker.known_window)

    def test_a_gap_requires_a_new_contiguous_observation(self):
        self.tracker.start_target(same_carrier=True)
        self.tracker.observe(29.,(.1,0.))
        self.tracker.observe(29.1,(.1,0.))
        self.tracker.observe(29.4,(.1,0.))
        self.assertIsNone(self.tracker.permit(29.4,required_s=.1))
