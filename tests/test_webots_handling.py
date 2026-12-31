"""Optional handling checks; no physical hardware or Webots process."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

AVAILABLE=all(importlib.util.find_spec(name) for name in ('cv2','numpy','qrcode','PIL'))


@unittest.skipUnless(AVAILABLE,'optional handling image dependencies not installed')
class HandlingTests(unittest.TestCase):
    def test_turntable_observation_centers_wrist_optical_axis_on_mapped_disc(self):
        from unittest.mock import Mock
        from simulation.webots.mecanum.handling import Arm, HandlingFault
        from simulation.webots.mecanum.vision import project_down

        arm = Arm.__new__(Arm)
        arm.move = Mock()
        for cx, cy in ((.30, 0.), (.30, .008)):
            arm.region = (cx, cy, .11)
            arm.view_turntable()
            q = arm.move.call_args.kwargs
            projected = project_down((319.5, 239.5), 640, 480, 1.3, q['yaw'],
                                     .06+q['reach'], .18+q['lift'], .15)
            self.assertLess(math.dist(projected, (cx, cy)), 1e-9)
            self.assertTrue(Arm.LIMITS['reach'][0] <= q['reach'] <= Arm.LIMITS['reach'][1])
        arm.region = (.15, 0., .11)
        with self.assertRaisesRegex(HandlingFault, 'turntable_view_unreachable'):
            arm.view_turntable()

    def test_lock_feedback_is_bounded_and_waits_for_actual_attachment(self):
        from unittest.mock import Mock
        from simulation.webots.mecanum.handling import Arm, HandlingFault
        arm = Arm.__new__(Arm)
        for feedback, answers, expected in [(True, [False, True], 2), (False, [True], 4)]:
            arm.feedback_handoffs = feedback
            arm.tick = Mock()
            arm.latch = Mock()
            arm.latch.isLocked.side_effect = answers
            self.assertEqual(arm.lock_payload(), expected)
            self.assertEqual(arm.tick.call_count, expected)
            arm.latch.lock.assert_called_once()
        arm.feedback_handoffs = True
        arm.tick = Mock()
        arm.latch.isLocked.side_effect = [False] * 4
        with self.assertRaisesRegex(HandlingFault, "grasp_lock_failed"):
            arm.lock_payload()
        self.assertEqual(arm.tick.call_count, 4)

    def test_tray_confirmation_reuses_only_same_tick_same_slot_and_colour(self):
        from unittest.mock import Mock
        from simulation.webots.mecanum.handling import Episode
        episode = Episode.__new__(Episode)
        episode.batch = episode.batches = 1
        episode.ledger = {}
        episode.event = Mock()
        episode.select_slot = Mock(return_value=(-.092, 0.))
        episode.adapter = Mock()
        episode.rig = Mock()
        episode.rig.s.getTime.return_value = 4.
        for enabled, xy, stamp, colour, accepted in [
            (True, (-.092, 0.), 4., 2, True), (True, (-.05, 0.), 4., 2, False),
            (True, (-.092, 0.), 3.96, 2, False), (True, (-.092, 0.), 4., 1, False),
            (False, (-.092, 0.), 4., 2, False),
        ]:
            episode.arm = Mock(feedback_handoffs=enabled, region=(-.092, 0., .035), payload_code=colour)
            proof = {"body_xy_m": xy, "received_s": stamp}
            episode.arm.put.return_value = proof
            episode.store(2, 1, "tray_2")
            self.assertEqual(episode.arm.locate.call_count, int(not accepted))
            self.assertIs(episode.event.call_args.kwargs["reused_release_frame"], accepted)
            if accepted:
                self.assertIs(episode.event.call_args.kwargs["observation"], proof)

    def test_reobserve_waits_for_failure_and_respects_yaw_travel(self):
        from unittest.mock import Mock, call
        from simulation.webots.mecanum.handling import Arm

        arm = Arm.__new__(Arm)
        arm.reobserve = True
        arm.readings = Mock(return_value={"yaw": 0.})
        arm.move = Mock()
        views = arm.viewpoints(True)
        self.assertEqual(next(views), 0)
        arm.move.assert_not_called()
        self.assertEqual(list(views), [1, 2])
        self.assertEqual(arm.move.call_args_list, [call(yaw=-.35), call(yaw=.35)])
        arm.readings.return_value = {"yaw": -3.1}
        self.assertEqual(list(arm.viewpoints(True)), [0, 2])
        arm.reobserve = False
        self.assertEqual(list(arm.viewpoints(True)), [0])


    def test_dock_stability_needs_consecutive_encoder_samples_and_pose(self):
        from unittest.mock import Mock
        from simulation.webots.mecanum.handling import Episode, HandlingFault
        from simulation.webots.mecanum.motion_profile import get_profile

        frame_count = get_profile("station-settle")["settle_encoder_frames"]
        station = Mock()
        encoder = Mock()
        encoder.getValue.side_effect = [0., 0., 0., .002] + [.002] * frame_count
        station.rig.sensors = [encoder] + [Mock(getValue=lambda: 0.) for _ in range(3)]
        station.waypoint.return_value = ((0., 0., 0.), True)
        self.assertTrue(Episode.confirm_stopped_at(station, (0., 0., 0.), {}, frame_count))
        self.assertEqual(station.tick.call_count, 3 + frame_count)
        station.send_stop.assert_called_once()

        encoder.getValue.side_effect = range(65)
        with self.assertRaisesRegex(HandlingFault, "arrival_wheels_not_settled"):
            Episode.confirm_stopped_at(station, (0., 0., 0.), {}, frame_count)
        encoder.getValue.side_effect = [0.]
        station.waypoint.return_value = ((0., .01, 0.), False)
        self.assertFalse(Episode.confirm_stopped_at(station, (0., 0., 0.), {}, frame_count))

    def test_setback_keeps_all_raw_targets_inside_nominal_arm_reach(self):
        from simulation.webots.arena.model import load_config
        from simulation.webots.mecanum.handling import Arm
        from simulation.webots.mecanum.scene import fixture_layout
        from simulation.webots.mecanum.motion_profile import get_profile

        layout, _ = fixture_layout(load_config())
        profile = get_profile("station-margin")
        dock = (0., .96 - profile["raw_dock_setback_m"])
        self.assertGreater(layout.raw_material_center[1], dock[1])
        for material in layout.raw_material_materials:
            extension = math.dist(dock, material.initial_world_position) - .06
            self.assertGreaterEqual(extension, Arm.LIMITS["reach"][0])
            self.assertLessEqual(extension, Arm.LIMITS["reach"][1])


    def test_gui_qr_preview_requires_confirmed_camera_event(self):
        import base64
        from types import SimpleNamespace
        from simulation.webots.mecanum.interactive import Session
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'images').mkdir()
            image=b'camera evidence bytes'
            (root/'images/task_qr.png').write_bytes(image)
            session=Session.__new__(Session)
            session.rig=SimpleNamespace(run_dir=root)
            session.scene={'handling':{'task_code_fixture':'fixture must not be displayed'}}
            session.publish=lambda **kwargs:None
            session.qr_observation=None
            session.event({'state':'read_code_route','batch':1})
            self.assertIsNone(session.qr_observation)
            observed={'text':'615+231+156+213','format':'competition-four-group'}
            session.event({'state':'task_confirmed','batch':1,'time_s':12.5,'observation':observed})
            preview=session.qr_observation
            self.assertEqual(preview['text'],observed['text'])
            self.assertEqual(base64.b64decode(preview['image_data_url'].split(',',1)[1]),image)
            session.event({'state':'raw_route','batch':1})
            self.assertIs(session.qr_observation,preview)

    def test_gui_missing_preview_does_not_abort_confirmed_task(self):
        from types import SimpleNamespace
        from simulation.webots.mecanum.interactive import Session
        with tempfile.TemporaryDirectory() as folder:
            session=Session.__new__(Session)
            session.rig=SimpleNamespace(run_dir=Path(folder))
            session.publish=lambda **kwargs:None
            observed={'text':'123+321','format':'experimental-two-group'}
            session.event({'state':'task_confirmed','batch':1,'time_s':1.,'observation':observed})
            self.assertEqual(session.qr_observation['text'],'123+321')
            self.assertIsNone(session.qr_observation['image_data_url'])

    def test_keyboard_mapping_and_space_stop(self):
        from simulation.webots.mecanum.interactive import Session
        from simulation.webots.mecanum.handling import HandlingCancelled
        class Keyboard:
            KEY=0xFF
            keys=[]
            def getKey(self): return self.keys.pop(0) if self.keys else -1
        class Clock:
            def getTime(self): return .1
            def wwiReceiveText(self): return None
            def wwiSendText(self,message): pass
        class Rig:
            pose=(0.,0.,0.);last_command=(0.,0.,0.);blocked=[]
            def command(self,*args): self.last_command=args or (0.,0.,0.)
        with tempfile.TemporaryDirectory() as folder:
            session=Session.__new__(Session);session.folder=Path(folder);session.s=Clock()
            session.keyboard=Keyboard();session.keyboard.keys=[ord('E')]
            session.rig=Rig();session.inputs=0;session.mode='manual';session.running=False
            session.active=(0.,0.,0.);session.expiry=0.;session.attempt=0
            session.last_publish=0.;session.last_result=None;session.state='idle'
            session.phase='idle';session.batch=0;session.fixture=object();session.notice=''
            session.episode=None
            session.poll()
            self.assertEqual(session.active,(0.,0.,-.5))
            event=json.loads((Path(folder)/'interactive_events.jsonl').read_text().splitlines()[-1])
            self.assertEqual(event['source'],'keyboard')
            session.running=True;session.keyboard.keys=[32]
            with self.assertRaises(HandlingCancelled): session.poll()
            self.assertEqual(session.rig.last_command,(0.,0.,0.))

    def test_gui_attempt_snapshots_and_fault_result(self):
        from simulation.webots.mecanum.interactive import prepare_attempt,finish_attempt
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as temporary:
            parent=Path(temporary);folder=parent/'attempt-001';folder.mkdir()
            for name in ('mecanum/scene.json','worlds/car_mecanum.wbt',
                         'controllers/mecanum_supervisor/mecanum_supervisor.py'):
                path=parent/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(name)
            original={'job_id':'gui-job','status':'interactive','source_sha256':{'module':'hash'}}
            meta=prepare_attempt(parent,folder,original,1)
            self.assertEqual(meta['status'],'running')
            self.assertEqual(meta['job_id'],'gui-job/attempt-001')
            self.assertEqual((folder/'worlds/car_mecanum.wbt').read_text(),'worlds/car_mecanum.wbt')
            rig=SimpleNamespace(geometry=lambda:{'ok':True},attachment_checks=8,step_count=2,
                max_wheel_center_error_m=0.,max_axle_error=0.,attachment_failure=None,
                s=SimpleNamespace(getTime=lambda:12.))
            finish_attempt(folder,meta,rig,None,'failed','constructor_fault')
            result=json.loads((folder/'result.json').read_text())
            self.assertEqual(result['failure'],'constructor_fault')
            self.assertEqual(result['trials'],[])
            self.assertTrue(result['wheel_attachments']['ok'])
            self.assertEqual(original['status'],'interactive')
            self.assertEqual(json.loads((folder/'run_meta.json').read_text())['status'],'failed')

    def test_stop_is_checked_before_grasp_synchronization(self):
        from simulation.webots.mecanum.handling import Episode,HandlingCancelled
        class Adapter:
            synced=False
            def sync(self): self.synced=True
        class Rig:
            interactive_poll=staticmethod(lambda: (_ for _ in ()).throw(HandlingCancelled('user_stop')))
        episode=Episode.__new__(Episode);episode.rig=Rig();episode.adapter=Adapter()
        with self.assertRaises(HandlingCancelled): episode.tick()
        self.assertFalse(episode.adapter.synced)

    def test_interactive_start_gate_and_duplicate_start(self):
        from simulation.webots.mecanum.interactive import Session
        class Rig:
            last_command=(0.,0.,0.)
            def command(self,*args): self.last_command=args or (0.,0.,0.)
        with tempfile.TemporaryDirectory() as folder:
            session=Session.__new__(Session)
            session.folder=Path(folder);session.s=type('Clock',(),{'getTime':lambda self:0.})()
            session.attempt=0;session.running=False;session.fixture=object();session.mode='manual'
            session.pending=False;session.cancel=False;session.active=(0.,0.,0.);session.expiry=0.
            session.inputs=0;session.rig=Rig();session.notice=''
            session.receive('START')
            self.assertFalse(session.pending)
            session.receive('MODE:auto');session.receive('START')
            self.assertTrue(session.pending)
            session.pending=False;session.running=True;session.receive('START')
            self.assertFalse(session.pending)
            self.assertIn('正在运行',session.notice)

    def test_real_qr_roundtrip_and_strict_payload(self):
        import cv2
        import numpy as np
        import qrcode
        from simulation.webots.mecanum.vision import decode_task,parse_task
        image=np.array(qrcode.make('231+312').convert('RGB'))[:,:,::-1].copy()
        hit=decode_task(image)
        self.assertEqual(hit['batches'],[[2,3,1],[3,1,2]])
        self.assertEqual(parse_task('456+654'),[[4,5,6],[6,5,4]])
        self.assertEqual(parse_task('163+316'),[[1,6,3],[3,1,6]])
        for invalid in ('112+321','123','123+456','123+321junk',' 123+321',None):
            with self.assertRaises(ValueError):parse_task(invalid)
        self.assertIsNone(decode_task(np.full((480,640,3),127,dtype=np.uint8)))
        official=np.array(qrcode.make('452+321+254+312').convert('RGB'))[:,:,::-1].copy()
        self.assertEqual(decode_task(official)['staging_slots'][1],[1,2,3])
        invalid=np.array(qrcode.make('452+321+254+311').convert('RGB'))[:,:,::-1].copy()
        self.assertIsNone(decode_task(invalid))

    def test_pixel_projection_matches_known_camera_rays(self):
        from simulation.webots.mecanum.vision import project_down
        # Independently project an off-centre point into the downward camera.
        width,height,fov=640,480,1.3
        focal=width/(2*math.tan(fov/2))
        for yaw in (0.,math.pi/2,-math.pi/3):
            qx,qy=.235,-.018
            depth=.30+.25-.15
            pixel=((width-1)/2+(.16-qy)/depth*focal,
                   (height-1)/2+(.30-qx)/depth*focal)
            actual=project_down(pixel,width,height,fov,yaw,.30,.30,.15)
            expected=(math.cos(yaw)*qx-math.sin(yaw)*qy,math.sin(yaw)*qx+math.cos(yaw)*qy)
            self.assertLess(math.dist(actual,expected),1e-12)

    def test_image_detector_rejects_edge_and_wrong_colour(self):
        import cv2
        import numpy as np
        from simulation.webots.mecanum.vision import detect_blocks
        image=np.full((480,640,3),128,dtype=np.uint8)
        cv2.rectangle(image,(290,205),(350,265),(0,0,220),-1)
        cv2.rectangle(image,(0,100),(20,140),(0,0,220),-1)
        hits=detect_blocks(image,1)
        self.assertEqual(len(hits),1)
        self.assertLess(math.dist(hits[0]['center_px'],(320,235)),1.)
        self.assertEqual(detect_blocks(image,2),[])
        # A rotated square still has a full rectangular top; the enclosing
        # axis-aligned box is only half filled at 45 degrees.
        cv2.fillConvexPoly(image,np.array([[100,200],[140,240],[100,280],[60,240]],dtype=np.int32),(220,0,0))
        self.assertEqual(len(detect_blocks(image,3)),1)

    def test_top_face_excludes_similar_blue_side(self):
        import cv2
        import numpy as np
        from simulation.webots.mecanum.vision import detect_blocks
        image=np.full((480,640,3),128,dtype=np.uint8)
        # A weak lighting difference is enough to bias the whole silhouette
        # by >8mm at the working height, so retain only the top rectangle.
        cv2.rectangle(image,(300,200),(360,260),(189,64,43),-1)
        cv2.fillConvexPoly(image,np.array([[360,200],[375,215],[375,275],[360,260]],dtype=np.int32),(183,65,45))
        hit=detect_blocks(image,3)[0]
        self.assertLess(math.dist(hit['center_px'],(330,230)),1.)

    def test_black_top_does_not_follow_specular_side(self):
        import cv2
        import numpy as np
        from simulation.webots.mecanum.vision import detect_blocks
        image=np.full((480,640,3),128,dtype=np.uint8)
        cv2.rectangle(image,(300,200),(360,260),(45,42,38),-1)
        cv2.fillConvexPoly(image,np.array([[360,200],[375,215],[375,275],[360,260]],dtype=np.int32),(50,45,40))
        hit=detect_blocks(image,5)[0]
        self.assertLess(math.dist(hit['center_px'],(330,230)),1.)

    def test_light_blue_stays_separate_from_grey_tray(self):
        import cv2
        import numpy as np
        from simulation.webots.mecanum.vision import detect_blocks
        image=np.full((480,640,3),128,dtype=np.uint8)
        cv2.circle(image,(330,250),110,(115,100,86),-1)
        cv2.rectangle(image,(300,200),(360,260),(210,171,86),-1)
        hit=detect_blocks(image,6)[0]
        self.assertLess(math.dist(hit['center_px'],(330,230)),1.)

    def test_fixture_separates_dynamic_blocks_from_turntable(self):
        from simulation.webots.mecanum.scene import generate
        with tempfile.TemporaryDirectory() as directory:
            paths,_,_=generate(directory,handling=True,task_code='231+312')
            text=paths['world'].read_text(encoding='utf-8')
            self.assertEqual(text.count('DEF TASK_BLOCK_'),3)
            self.assertEqual(text.count('physics Physics { density -1 mass .04 }'),3)
            self.assertIn('name "task_arm_camera"',text)
            self.assertIn('type "active"',text)
            self.assertIn('stationary_pick_fixture',text)
            self.assertNotIn('DEF MATERIAL_0',text)
            self.assertEqual(text.count('{'),text.count('}'))

    def test_six_colour_fixture_and_three_slot_geometry(self):
        import json
        from simulation.webots.mecanum.scene import generate
        with tempfile.TemporaryDirectory() as directory:
            paths,_,_=generate(directory,handling=True,task_code='456+654')
            text=paths['world'].read_text(encoding='utf-8')
            scene=json.loads(paths['scene'].read_text(encoding='utf-8'))
            self.assertEqual(scene['handling']['material_codes'],[4,5,6])
            semantic=json.loads(paths['map'].read_text(encoding='utf-8'))
            self.assertEqual([m['color_code'] for m in semantic['raw_material']['materials']],[4,5,6])
            self.assertTrue(semantic['qr_board']['decoder_implemented'])
            self.assertTrue(all('DEF TASK_BLOCK_'+str(code) in text for code in (4,5,6)))
            self.assertNotIn('DEF TASK_BLOCK_1 ',text)
            radius=scene['handling']['slot_radius_m']
            self.assertGreater(math.sqrt(3)*radius,math.sqrt(2)*.06)
            self.assertLess(radius+math.sqrt(2)*.03,scene['handling']['tray_radius_m'])

    def test_two_batch_fixture_requires_official_task_and_unique_copies(self):
        import json
        from simulation.webots.mecanum.scene import generate
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):generate(directory,handling=True,batches=2,task_code='452+254')
            paths,_,_=generate(directory,handling=True,batches=2,task_code='452+321+254+312')
            scene=json.loads(paths['scene'].read_text(encoding='utf-8'))
            self.assertEqual(scene['handling']['object_ids'],[2,4,5,8,10,11])
            self.assertEqual(scene['handling']['qr_size_m'],.08)
            # Copies are created by the recorded loading actor, not hidden
            # at the start or teleported from an off-field reserve.
            text=paths['world'].read_text(encoding='utf-8')
            self.assertEqual(text.count('DEF TASK_BLOCK_'),3)
            self.assertNotIn('DEF TASK_BLOCK_8 ',text)

    def test_arm_limits_and_base_motion_interlock(self):
        from simulation.webots.mecanum.handling import Arm,HandlingFault
        from types import SimpleNamespace
        arm=Arm.__new__(Arm)
        arm.rig=SimpleNamespace(last_command=(.01,0.,0.),s=SimpleNamespace(getTime=lambda:0.))
        with self.assertRaisesRegex(HandlingFault,'stopped'):arm.move(reach=.1)
        arm.rig.last_command=(0.,0.,0.)
        for target in ({'reach':.5},{'lift':float('nan')},{'grip':-.001}):
            with self.assertRaisesRegex(HandlingFault,'joint_limit'):arm.move(**target)

    def test_arm_workspace_summary_is_bounded_and_reproducible(self):
        from simulation.webots.mecanum.arm_geometry import workspace_summary
        summary=workspace_summary()
        sweep=summary['sweep']
        self.assertEqual(sweep['sample_count'],2000)
        self.assertEqual(sweep['unsafe_sample_count'],152)
        self.assertAlmostEqual(sweep['safe_sample_fraction'],.924)
        self.assertEqual(sweep['resolution'],{'yaw':25,'reach':10,'lift':8})
        self.assertGreaterEqual(sweep['minimum_sampled_palm_bottom_m'],.03)

    def test_final_docking_does_not_accept_navigation_tolerance(self):
        from simulation.webots.mecanum.core import waypoint_command
        pose=(1.0351,1.04,0.)
        target=(1.04,1.04,0.)
        # Normal arrival may leave a 280mm chassis outside a 300mm start box.
        self.assertTrue(waypoint_command(pose,target)[1])
        command,arrived=waypoint_command(pose,target,position_tolerance=.0005,yaw_tolerance=.001)
        self.assertFalse(arrived)
        self.assertGreater(command[0],0.)

    def test_official_task_maps_second_stack_by_first_colour(self):
        from simulation.webots.mecanum.task_plan import competition_task
        task=competition_task('452+321+254+312')
        self.assertEqual(task['batches'],[[4,5,2],[2,5,4]])
        self.assertEqual(task['roughing_slots'],[[3,2,1],[3,1,2]])
        self.assertEqual(task['staging_slots'],[[3,2,1],[1,2,3]])
        for invalid in ('452+321+254+311','452+321+256+312',
                        '442+321+244+312','452+421+254+312','452+254'):
            with self.assertRaises(ValueError): competition_task(invalid)

    def test_all_25920_legal_official_task_mappings(self):
        from itertools import combinations,permutations
        from simulation.webots.mecanum.task_plan import competition_task
        rings=list(permutations((1,2,3)))
        count=0
        for colours in combinations(range(1,7),3):
            for first in permutations(colours):
                for first_rings in rings:
                    for second in permutations(colours):
                        for second_rings in rings:
                            groups=(first,first_rings,second,second_rings)
                            task=competition_task('+'.join(''.join(map(str,g)) for g in groups))
                            for colour,ring in zip(second,task['staging_slots'][1]):
                                self.assertEqual(first[first_rings.index(ring)],colour)
                            self.assertEqual(task['roughing_slots'][1],list(second_rings))
                            count+=1
        self.assertEqual(count,25920)

    def test_turntable_angle_is_continuous_at_stop_and_restart(self):
        from simulation.webots.mecanum.raw_turntable import TurntableMotion
        for period in (6.,10.):
            for direction in (-1,1):
                motion=TurntableMotion(period_s=period,dwell_s=12.,direction=direction,
                                       stop_offset_rad=.23,time_offset_s=0.)
                for boundary in (period,period+12.):
                    self.assertLess(abs(motion.angle(boundary+1e-7)-motion.angle(boundary-1e-7)),3e-7)
                self.assertAlmostEqual(motion.angle(period+5.),.23+direction*2*math.pi)
                self.assertAlmostEqual(motion.angle(2*period+12.),.23+direction*4*math.pi)
        with self.assertRaises(ValueError):TurntableMotion(period_s=5.9)
        with self.assertRaises(ValueError):TurntableMotion(dwell_s=float('nan'))

    def test_image_window_learns_repeated_dwells_without_clock_settings(self):
        from simulation.webots.mecanum.raw_window import MotionWindow
        tracker=MotionWindow();permits=[]
        # This test synthesizes only observed XY, not phase input to tracker.
        for index in range(850):
            t=index*.096;phase=t%18.
            angle=2*math.pi*min(phase/6.,1.)
            point=(.30+.10*math.cos(angle),.10*math.sin(angle))
            tracker.observe(t,point)
            permit=tracker.permit(t)
            if permit:permits.append((t,permit))
        self.assertTrue(permits)
        self.assertTrue(all(len(p['completed_dwells_s'])>=2 and p['remaining_s']>=6. for _,p in permits))
        self.assertGreater(permits[0][0],36.)

    def test_motion_window_refuses_continuous_short_or_unobserved_stops(self):
        from simulation.webots.mecanum.raw_window import MotionWindow
        for dwell in (0.,1.):
            tracker=MotionWindow()
            for index in range(1000):
                t=index*.096;phase=t%(6.+dwell)
                angle=2*math.pi*min(phase/6.,1.)
                tracker.observe(t,(.3+.1*math.cos(angle),.1*math.sin(angle)))
                self.assertIsNone(tracker.permit(t))
        tracker=MotionWindow()
        for index in range(400):
            tracker.observe(index*.096,(.3,0.))
            self.assertIsNone(tracker.permit(index*.096))

    def test_motion_window_invalidates_gaps_missing_frames_and_bad_time(self):
        from simulation.webots.mecanum.raw_window import MotionWindow
        tracker=MotionWindow();tracker.durations=[11.,11.]
        for index in range(20):
            t=index*.096
            tracker.observe(t,(.3+.005*index,0.) if index<8 else (.34,0.))
        self.assertIsNotNone(tracker.permit(t))
        tracker.observe(t+.5,(.34,0.))
        self.assertIsNone(tracker.permit(t+.5))
        tracker.observe(t+.596,None)
        self.assertIsNone(tracker.permit(t+.596))
        with self.assertRaises(ValueError):tracker.observe(t+.596,(.34,0.))
        with self.assertRaises(ValueError):tracker.observe(float('nan'),(.34,0.))

    def test_pi_stm32_bridge_accepts_ordered_fresh_motion_and_watchdog_stops(self):
        from simulation.webots.mecanum.bridge import RaspberryPiEndpoint,STM32Endpoint
        pi,stm=RaspberryPiEndpoint(),STM32Endpoint(watchdog_s=.16)
        self.assertTrue(stm.receive(pi.motion(.0,.1,.02,-.03),.0))
        self.assertEqual(stm.last_command,(.1,.02,-.03))
        self.assertEqual(stm.tick(.161),(0.,0.,0.))
        self.assertTrue(stm.last_kind.startswith('stop:watchdog'))
        self.assertEqual(stm.stats.accepted,1)

    def test_pi_stm32_bridge_rejects_crc_duplicate_future_and_bad_motion(self):
        from simulation.webots.mecanum.bridge import RaspberryPiEndpoint,STM32Endpoint,encode
        pi,stm=RaspberryPiEndpoint(),STM32Endpoint()
        good=pi.motion(1.,.1,0.,0.)
        self.assertTrue(stm.receive(good,1.))
        self.assertFalse(stm.receive(good,1.01))
        self.assertFalse(stm.receive(good[:-1]+b'0',1.02))
        self.assertFalse(stm.receive(pi.motion(2.,.1,0.,0.),1.0))
        invalid=encode('motion',9,1.03,{'vx':.6,'vy':0.,'wz':0.})
        self.assertFalse(stm.receive(invalid,1.03))
        self.assertGreaterEqual(stm.stats.duplicate,1)
        self.assertGreaterEqual(stm.stats.crc_errors,1)
        self.assertGreaterEqual(stm.stats.stale,1)

    def test_pi_observation_frames_are_crc_checked_without_scene_truth(self):
        from simulation.webots.mecanum.bridge import RaspberryPiEndpoint,decode
        pi=RaspberryPiEndpoint()
        vision=decode(pi.observation('vision',2.,{'code':4,'x_m':.2,'y_m':-.1}))
        radar=decode(pi.observation('radar',2.032,{'ranges_m':[.5,.6],'frame':'base_link'}))
        self.assertEqual((vision['kind'],vision['seq']),( 'vision',0))
        self.assertEqual((radar['kind'],radar['seq']),( 'radar',1))

    def test_bridge_fault_injector_drops_and_corrupts_only_requested_sequences(self):
        from simulation.webots.mecanum.bridge import FaultInjector,RaspberryPiEndpoint
        pi=RaspberryPiEndpoint();injector=FaultInjector(drop_start=2,drop_count=2,corrupt_seq=5)
        frames=[pi.motion(i*.032,.1,0.,0.) for i in range(7)]
        self.assertIsNotNone(injector.apply(frames[0],0))
        self.assertIsNotNone(injector.apply(frames[1],1))
        self.assertIsNone(injector.apply(frames[2],2));self.assertIsNone(injector.apply(frames[3],3))
        self.assertNotEqual(injector.apply(frames[5],5),frames[5])

    def test_bridge_fault_injector_duplicates_only_requested_sequence(self):
        from simulation.webots.mecanum.bridge import FaultInjector,RaspberryPiEndpoint,STM32Endpoint
        pi=RaspberryPiEndpoint();stm=STM32Endpoint();injector=FaultInjector(duplicate_seq=2)
        frames=[pi.motion(i*.032,.1,0.,0.) for i in range(4)]
        for seq,frame in enumerate(frames):
            delivered=injector.apply_batch(frame,seq)
            self.assertEqual(len(delivered),2 if seq==2 else 1)
            for copy_index,copy in enumerate(delivered):
                accepted=stm.receive(copy,seq*.032)
                if seq==2 and copy_index==1:self.assertFalse(accepted)
        self.assertEqual(stm.stats.duplicate,1)
        self.assertEqual(stm.stats.dropped,1)

    def test_bridge_frames_can_be_recorded_and_replayed_without_webots(self):
        import json
        from simulation.webots.mecanum.bridge import RaspberryPiEndpoint,STM32Endpoint
        from simulation.webots.mecanum.bridge_replay import write_log,replay_log
        pi=RaspberryPiEndpoint()
        frames=[pi.motion(0.00,.12,0.,0.),pi.motion(.05,.12,.01,0.),
                pi.motion(.10,.12,0.,0.)]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'capture.jsonl'
            write_log(path,[
                {'tx_time_s':0.,'rx_time_s':0.,'frame':frames[0]},
                {'tx_time_s':.05,'rx_time_s':.05,'frame':frames[1], 'delivered':False},
                {'tx_time_s':.10,'rx_time_s':.10,'frame':frames[2]},
            ])
            result=replay_log(path,STM32Endpoint(watchdog_s=.16))
            self.assertEqual([row['accepted'] for row in result['rows']],[True,False,True])
            self.assertEqual(result['stats']['accepted'],2)
            self.assertEqual(sum(not row['delivered'] for row in result['rows']),1)
            self.assertEqual(result['last_command'],(.12,0.,0.))
            self.assertEqual(result['last_kind'],'motion')
            self.assertEqual(len(path.read_text(encoding='utf-8').splitlines()),3)

    def test_bridge_replay_rejects_nonmonotonic_time_and_invalid_base64(self):
        import json
        from simulation.webots.mecanum.bridge import RaspberryPiEndpoint
        from simulation.webots.mecanum.bridge_replay import write_log,replay_log
        pi=RaspberryPiEndpoint();frame=pi.motion(0.,.1,0.,0.)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'capture.jsonl'
            with self.assertRaises(ValueError):
                write_log(path,[{'tx_time_s':1.,'frame':frame},{'tx_time_s':.5,'frame':frame}])
            path.write_text(json.dumps({'index':0,'tx_time_s':0.,'rx_time_s':0.,
                                        'delivered':True,'seq':0,'kind':'motion',
                                        'frame_b64':'%%%'}),encoding='utf-8')
            with self.assertRaises(ValueError):replay_log(path)

    def test_bridge_replay_rejects_ambiguous_row_types(self):
        import json
        from simulation.webots.mecanum.bridge import RaspberryPiEndpoint
        from simulation.webots.mecanum.bridge_replay import write_log
        pi=RaspberryPiEndpoint();frame=pi.motion(0.,.1,0.,0.)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'capture.jsonl'
            write_log(path,[{'tx_time_s':0.,'rx_time_s':0.,'frame':frame}])
            row=json.loads(path.read_text(encoding='utf-8'))
            row['delivered']='false'
            path.write_text(json.dumps(row),encoding='utf-8')
            from simulation.webots.mecanum.bridge_replay import replay_log
            with self.assertRaisesRegex(ValueError,'metadata'):replay_log(path)
            row['delivered']=False;row['rx_time_s']='0'
            path.write_text(json.dumps(row),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'timestamps'):replay_log(path)

    def test_bridge_capture_preserves_corrupted_frames_for_replay(self):
        from simulation.webots.mecanum.bridge import RaspberryPiEndpoint,STM32Endpoint
        from simulation.webots.mecanum.bridge_replay import write_log,replay_log
        pi=RaspberryPiEndpoint();good=pi.motion(0.,.1,0.,0.)
        broken=good[:-1]+(b'0' if good[-1:]!=b'0' else b'1')
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'capture.jsonl'
            write_log(path,[{'tx_time_s':0.,'rx_time_s':0.,'frame':broken,'seq':0,'kind':'motion'}])
            result=replay_log(path,STM32Endpoint())
            self.assertFalse(result['rows'][0]['accepted'])
            self.assertEqual(result['stats']['crc_errors'],1)

    def test_recovery_retries_only_bounded_task_qr_failures(self):
        from simulation.webots.mecanum.recovery import RecoveryController
        recovery=RecoveryController(qr_retry_limit=2)
        self.assertEqual(recovery.on_fault('qr_timeout')['action'],'retry_qr')
        self.assertEqual(recovery.on_fault('qr_timeout')['action'],'retry_qr')
        self.assertEqual(recovery.on_fault('qr_timeout')['action'],'safe_stop')
        self.assertEqual(recovery.state,'safe_stop')
        self.assertEqual(recovery.on_fault('qr_timeout')['action'],'safe_stop')
        self.assertEqual(recovery.snapshot()['attempts']['qr_timeout'],3)
        with self.assertRaisesRegex(RuntimeError,'terminal'):
            recovery.complete('task_qr')

    def test_recovery_fails_safe_for_transport_or_payload_faults(self):
        from simulation.webots.mecanum.recovery import RecoveryController
        for reason,payload in (('bridge_motion_rejected:stop:watchdog',False),
                               ('grasp_lock_failed',True),('navigation_timeout',False)):
            recovery=RecoveryController()
            decision=recovery.on_fault(reason,payload_locked=payload)
            self.assertEqual(decision['action'],'safe_stop')
            self.assertEqual(recovery.snapshot()['state'],'safe_stop')

    def test_timing_summary_is_monotonic_and_phase_based(self):
        from simulation.webots.mecanum.timing import summarize
        result=summarize([{'state':'read_code','time_s':1.0},
                          {'state':'raw_route','time_s':2.5},
                          {'state':'complete','time_s':4.0}],4.25)
        self.assertEqual(result['event_count'],3)
        self.assertAlmostEqual(result['total_time_s'],3.25)
        self.assertAlmostEqual(result['phase_durations_s']['read_code'],1.5)
        self.assertAlmostEqual(result['phase_durations_s']['complete'],.25)
        with self.assertRaises(ValueError):summarize([{'state':'a','time_s':2.}, {'state':'b','time_s':1.}])

    def test_simulation_referee_checks_invariants_and_optional_time_limit(self):
        from simulation.webots.mecanum.referee import evaluate
        base={'ok':True,'failure':None,
              'bridge':{'dropped':0,'stale':0,'duplicate':0,'crc_errors':0},
              'timing':{'total_time_s':10.,'fault_time_s':0.}}
        self.assertTrue(evaluate(base)['passed'])
        self.assertTrue(evaluate(base,time_limit_s=10.)['checks']['within_time_limit'])
        self.assertFalse(evaluate(base,time_limit_s=9.)['passed'])
        base['bridge']['duplicate']=1
        self.assertFalse(evaluate(base)['passed'])

    def test_seeded_competition_tasks_are_legal_and_reproducible(self):
        from simulation.webots.mecanum.task_plan import competition_task,random_competition_task
        values=[random_competition_task(seed) for seed in (0,1,7,42,2027)]
        self.assertEqual(values,[random_competition_task(seed) for seed in (0,1,7,42,2027)])
        for text in values:
            parsed=competition_task(text)
            self.assertEqual(parsed['format'],'competition-four-group')
            self.assertEqual(set(parsed['batches'][0]),set(parsed['batches'][1]))
        with self.assertRaises(ValueError):random_competition_task(True)


if __name__=='__main__':unittest.main()
