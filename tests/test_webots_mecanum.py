"""Independent signs, analytic paths, limits and collision regressions."""
import copy
import json
import math
from pathlib import Path
import tempfile
import unittest
from simulation.webots.mecanum.core import load_robot, inverse, forward, integrate, guarded_step, waypoint_command
from simulation.webots.mecanum.scene import generate, fixture_layout, car_node
from simulation.webots.arena.model import load_config
from simulation.webots.mecanum.planner import Planner, angle_delta
from simulation.webots.mecanum.perception import ScanMap, decode_scan, fit_circle
from simulation.webots.mecanum.coverage import Coverage
from simulation.webots.mecanum.odometry import Odometry

class MecanumTests(unittest.TestCase):
    def setUp(self):
        self.config=load_robot()
        self.p=self.config['params']
        self.layout,_=fixture_layout(load_config())

    def test_coverage_clear_scan_and_stopping(self):
        monitor=Coverage(offset=(0,0))
        self.assertFalse(monitor.permits((0,0,0),(.1,0,0),0,self.p)['allowed'])
        self.assertTrue(monitor.observe([math.inf]*720,(0,0,0),1))
        for command in [(0.1,0,0),(-.1,0,0),(0,.1,0),(0,0,.3)]:
            self.assertTrue(monitor.permits((0,0,0),command,1,self.p)['allowed'])
        self.assertTrue(monitor.permits((0,0,0),(0,0,0),10,self.p)['allowed'])
        self.assertFalse(monitor.permits((0,0,0),(.1,0,0),1.26,self.p)['allowed'])

    def test_coverage_does_not_see_through_returns(self):
        monitor=Coverage(offset=(0,0))
        monitor.observe([.12]*720,(0,0,0),1)
        result=monitor.permits((0,0,0),(.1,0,0),1,self.p)
        self.assertFalse(result['allowed'])
        self.assertEqual(result['reason'],'unobserved_sweep')
        self.assertGreater(result['point_m'][0],.14)

    def test_coverage_free_space_expires_and_moves_with_scan_frame(self):
        monitor=Coverage(offset=(0,0))
        monitor.observe([math.inf]*720,(1,2,math.pi/2),1)
        self.assertIn((100,230),monitor.free)
        self.assertNotIn((0,0),monitor.free)
        monitor.observe([.03]*720,(1,2,math.pi/2),4.01)
        self.assertNotIn((100,230),monitor.free)
        self.assertFalse(monitor.permits((1,2,math.pi/2),(.1,0,0),4.01,self.p)['allowed'])

    def test_coverage_bad_frame_latches_and_replay_is_rejected(self):
        monitor=Coverage(offset=(0,0))
        monitor.observe([math.inf]*720,(0,0,0),1)
        self.assertFalse(monitor.observe([math.nan]*720,(0,0,0),1.1))
        self.assertFalse(monitor.permits((0,0,0),(.1,0,0),1.1,self.p)['allowed'])
        self.assertTrue(monitor.observe([math.inf]*720,(0,0,0),1.2))
        self.assertFalse(monitor.observe([math.inf]*720,(0,0,0),1.2))
        self.assertFalse(monitor.permits((0,0,0),(.1,0,0),1.2,self.p)['allowed'])

    def test_coverage_samples_full_body_and_rotation(self):
        monitor=Coverage(offset=(0,0))
        monitor.observe([math.inf]*720,(0,0,0),1)
        # Remove evidence beside the left edge; centre ray remains clear.
        monitor.free={key:stamp for key,stamp in monitor.free.items() if key[1]<13}
        self.assertFalse(monitor.permits((0,0,0),(0,.1,0),1,self.p)['allowed'])
        self.assertFalse(monitor.permits((0,0,0),(0,0,.5),1,self.p)['allowed'])

    def test_odometry_analytic_translation_and_imu_frame(self):
        estimator=Odometry(self.p,(0,0,math.pi/2),[0]*4,0)
        self.assertTrue(estimator.update([.1]*4,math.pi/2,.032))
        self.assertAlmostEqual(estimator.pose[0],0)
        self.assertAlmostEqual(estimator.pose[1],.004)
        self.assertEqual(estimator.updates,1)

    def test_odometry_shortest_heading_residual_and_prediction(self):
        estimator=Odometry(self.p,(0,0,math.pi-.02),[0]*4,0)
        self.assertTrue(estimator.update([0]*4,-math.pi+.02,.032))
        self.assertAlmostEqual(estimator.max_heading_residual,.04)
        self.assertAlmostEqual(math.sin(estimator.pose[2]),math.sin(-math.pi+.02))
        rates=inverse(0,0,.3,self.p)
        self.assertTrue(estimator.update([v*.032 for v in rates],-math.pi+.02,.064))
        self.assertAlmostEqual(estimator.pose[2],math.pi+.02+.3*.032)

    def test_odometry_bad_data_and_discontinuity_do_not_move(self):
        for angles,yaw,t,fault in [([math.nan]*4,0,.032,'invalid_or_stale_odometry'),
                ([0]*4,math.inf,.032,'invalid_or_stale_odometry'),
                ([0]*4,0,0,'invalid_or_stale_odometry'),
                ([0]*4,0,.2,'invalid_or_stale_odometry'),
                ([10]*4,0,.032,'encoder_discontinuity'),
                ([0]*4,.5,.032,'heading_inconsistent')]:
            estimator=Odometry(self.p,(0,0,0),[0]*4,0)
            self.assertFalse(estimator.update(angles,yaw,t))
            self.assertEqual(estimator.pose,(0,0,0))
            self.assertEqual(estimator.fault,fault)

    def test_hand_calculated_wheel_signs(self):
        # r=0.04, k=(0.20+0.22)/2=0.21, FL FR RL RR.
        for command,expected in [((.12,0,0),(3,3,3,3)),((0,.12,0),(-3,3,3,-3)),((0,0,.4),(-2.1,2.1,-2.1,2.1))]:
            for a,b in zip(inverse(*command,self.p),expected): self.assertAlmostEqual(a,b)
            for a,b in zip(inverse(*[-v for v in command],self.p),[-v for v in expected]): self.assertAlmostEqual(a,b)

    def test_scan_decoder_no_return_and_finite_corruption(self):
        cloud=[(-math.inf,math.nan,math.nan),(.3,0.,0.)]
        self.assertEqual(decode_scan(cloud,[math.inf,.3],expected=2)[0],(math.inf,)*3)
        for cloud,ranges in [([(math.nan,0,0)],[.3]), ([(.3,0,0)],[-math.inf]), ([(.5,0,0)],[.3]),
                              ([(.3,0,0)],[math.nan]), ([],[.3])]:
            with self.assertRaises(ValueError): decode_scan(cloud,ranges,expected=1)

    def test_scan_world_frame_self_filter_and_size_bound(self):
        memory=ScanMap()
        self.assertTrue(memory.ingest([(.3,0.,0.),(-.155,0.,0.)],(1.,2.,math.pi/2),1.,self.p))
        self.assertEqual(len(memory.cells),1)
        obstacle=memory.obstacles()[0]
        # Observed surface at (1,2.455), possible far side of 50mm pillar.
        self.assertLessEqual(math.hypot(obstacle.x-1,obstacle.y-2.505),obstacle.radius_m)
        self.assertTrue(memory.healthy(1.25))
        self.assertFalse(memory.healthy(1.251))
        self.assertFalse(memory.healthy(.9))

    def test_scan_invalid_frame_is_atomic_and_latches_fault(self):
        memory=ScanMap()
        self.assertTrue(memory.ingest([(.3,0.,0.)],(0,0,0),1,self.p))
        old=dict(memory.cells)
        self.assertFalse(memory.ingest([(.4,0.,0.),(math.nan,0.,0.)],(0,0,0),2,self.p))
        self.assertEqual(memory.cells,old)
        self.assertFalse(memory.healthy(1.1))
        self.assertEqual(memory.last_time,1)
        self.assertTrue(memory.ingest([(math.inf,)*3],(0,0,0),3,self.p))
        self.assertTrue(memory.healthy(3))
        self.assertEqual(memory.cells,old)  # No unsupported free-space clearing.

    def test_scan_missing_empty_replay_and_capacity_stop(self):
        memory=ScanMap()
        self.assertFalse(memory.healthy(0))
        self.assertFalse(memory.ingest([],(0,0,0),0,self.p))
        self.assertTrue(memory.ingest([(math.inf,)*3],(0,0,0),1,self.p))
        self.assertFalse(memory.ingest([(math.inf,)*3],(0,0,0),1,self.p))
        self.assertFalse(memory.healthy(1))
        memory=ScanMap()
        memory.cells={(i,0):(i*.04,0.) for i in range(1024)}
        self.assertFalse(memory.ingest([(.3,0.,0.)],(0,2,0),1,self.p))
        self.assertEqual(memory.fault,'map_capacity')

    def test_scan_does_not_assume_unseen_obstacles(self):
        memory=ScanMap()
        memory.ingest([(.9,0.,0.),(.3,0.,.1),(math.inf,)*3],(0,0,0),1,self.p)
        self.assertEqual(memory.obstacles(),())

    def test_generated_sensor_is_onboard_and_generic(self):
        world=car_node(self.config)
        self.assertIn('name "navigation_lidar"',world)
        self.assertIn('translation 0.155 0 0.09',world)
        self.assertIn('horizontalResolution 720',world)

    def test_scan_circle_fit_and_sparse_reobservation(self):
        # Visible near arc of a 50mm cylinder at body x=.455.
        points=[(.3+.025*math.cos(a),.025*math.sin(a),0.)
                for a in [math.pi*.7+i*.06 for i in range(30)]]
        fitted=fit_circle([p[:2] for p in points])
        self.assertIsNotNone(fitted)
        for actual,expected in zip(fitted,(.3,0,.025)): self.assertAlmostEqual(actual,expected,places=8)
        self.assertIsNone(fit_circle([(0,0),(.01,0),(.02,0),(.03,0)]))
        memory=ScanMap()
        memory.ingest(points,(0,0,0),1,self.p)
        self.assertEqual(len(memory.circle_cells),1)
        before=memory.obstacles()
        self.assertAlmostEqual(before[0].radius_m,.033,places=8)
        memory.ingest(points[:2],(0,0,0),2,self.p)
        self.assertEqual(memory.obstacles(),before)

    def test_encoder_forward_mapping(self):
        for wheels,wanted in [((2,2,2,2),(.08,0,0)),((-2,2,2,-2),(0,.08,0)),((-2,2,-2,2),(0,0,.08/.21))]:
            for a,b in zip(forward(wheels,self.p),wanted): self.assertAlmostEqual(a,b)

    def test_waypoint_world_to_body_and_shortest_turn(self):
        command, reached = waypoint_command((0, 0, math.pi/2), (1, 0, math.pi/2))
        self.assertFalse(reached)
        self.assertAlmostEqual(command[0], 0)
        self.assertAlmostEqual(command[1], -.12)
        command, reached = waypoint_command((0, 0, math.pi-.1), (0, 0, -math.pi+.1))
        self.assertFalse(reached)
        self.assertAlmostEqual(command[2], .3)
        self.assertEqual(waypoint_command((0, 0, 0), (0, 0, 2*math.pi)), ((0., 0., 0.), True))
        with self.assertRaises(ValueError): waypoint_command((0, 0, math.nan), (0, 0, 0))

    def test_waypoint_converges_from_rotated_frame(self):
        pose = (-.3, 0., math.pi/2)
        target = (.3, 0., 0.)
        reached = False
        for _ in range(1000):
            command, reached = waypoint_command(pose, target)
            if reached: break
            self.assertLessEqual(math.hypot(*command[:2]), .12+1e-12)
            self.assertLessEqual(abs(command[2]), .5)
            delta = forward([w*.032 for w in inverse(*command, self.p)], self.p)
            pose = integrate(pose, delta)
        self.assertTrue(reached)
        self.assertLessEqual(math.hypot(pose[0]-target[0], pose[1]-target[1]), .005)
        self.assertLessEqual(abs(pose[2]), .01)

    def test_planner_detours_have_independent_dense_sweep(self):
        for start, goal in [((-.85,.425,0), (0,.425,0)), ((.85,.45,0), (.85,1.04,0))]:
            planner = Planner(self.layout, self.p)
            self.assertFalse(planner.edge_allowed(start, goal))
            result = planner.plan(start, goal)
            self.assertEqual(result['status'], 'ok')
            self.assertEqual(tuple(result['path'][0]), start)
            self.assertEqual(tuple(result['path'][-1]), goal)
            self.assertGreater(len(result['path']), 2)
            # Check smoothed output with the separate runtime 1mm sweep guard,
            # not the planner's 10mm sampler or cached collision results.
            for a,b in zip(result['path'], result['path'][1:]):
                dx,dy = b[0]-a[0], b[1]-a[1]
                da=angle_delta(a[2],b[2])
                count=max(1,math.ceil((math.hypot(dx,dy)+planner.radius*abs(da))/.001))
                # Independently sample the world-linear pose edge, rather than
                # integrating one constant body twist (which traces an arc).
                for i in range(count+1):
                    t=i/count
                    self.assertTrue(self.layout.check_robot_pose(
                        a[0]+t*dx,a[1]+t*dy,a[2]+t*da,
                        length=self.p['length_m'],width=self.p['width_m'])['allowed'])
            # Also execute the real sampled wheel/controller loop. Carry the
            # residual waypoint error forward instead of resetting each leg.
            actual=start
            for target in result['path'][1:]:
                for _ in range(1400):
                    command,reached=waypoint_command(actual,target)
                    if reached: break
                    delta=forward([w*.032 for w in inverse(*command,self.p)],self.p)
                    actual,why=guarded_step(self.layout,actual,delta,self.p)
                    self.assertFalse(why)
                self.assertTrue(reached)
            self.assertLessEqual(math.dist(actual[:2],goal[:2]),.005)

    def test_planner_exact_endpoints_and_rotated_goal(self):
        start, goal = (0.,-.743,math.pi/2), (.733,0.,-.1)
        result = Planner(self.layout,self.p).plan(start, goal)
        self.assertEqual(result['status'], 'ok')
        self.assertEqual(result['path'][0], start)
        self.assertEqual(result['path'][-1], goal)
        same = Planner(self.layout,self.p).plan(start,start)
        self.assertEqual(same['status'], 'ok')
        self.assertEqual(same['path'], [start])

    def test_planner_combines_translation_and_rotation(self):
        class OpenMap:
            def check_robot_pose(self,x,y,yaw,*,length,width):
                return {'allowed': abs(x)+length/2 < .9 and abs(y)+width/2 < .9}
        planner=Planner(OpenMap(),self.p)
        start,goal=(0.,0.,0.),(.2,0.,math.pi/2)
        result=planner.plan(start,goal)
        self.assertEqual(result['status'],'ok')
        self.assertEqual(result['path'],[start,goal])
        self.assertGreater(math.hypot(goal[0]-start[0],goal[1]-start[1]),0.)
        self.assertGreater(abs(angle_delta(start[2],goal[2])),0.)
        self.assertTrue(planner.edge_allowed(start,goal))

    def test_planner_offgrid_goal_around_tight_pillar(self):
        from simulation.webots.arena.layout import Obstacle
        self.layout.obstacles=(Obstacle(0,.85,.85,.0332,.1,0),)
        planner=Planner(self.layout,self.p)
        result=planner.plan((.85,.1304,math.pi/2),(.85,1.04,math.pi/2))
        self.assertEqual(result['status'],'ok')
        for a,b in zip(result['path'],result['path'][1:]): self.assertTrue(planner.edge_allowed(a,b))

    def test_planner_invalid_input_and_occupied_endpoints(self):
        planner = Planner(self.layout,self.p)
        for a,b,status in [((2,0,0),(0,0,0),'invalid_start'),
                           ((0,0,0),(.425,.425,0),'invalid_goal'),
                           ((0,0,0),(.85,.85,0),'invalid_goal')]:
            result = planner.plan(a,b)
            self.assertEqual(result['status'],status)
            self.assertFalse(result['path'])
        for target in [(math.nan,0,0),(0,0,math.inf),(0,0)]:
            with self.assertRaises(ValueError): planner.plan((0,0,0),target)
        for kwargs in ({'resolution':0},{'headings':True},{'clearance':-.01}):
            with self.assertRaises(ValueError): Planner(self.layout,self.p,**kwargs)

    def test_planner_search_limits_fail_closed(self):
        planner = Planner(self.layout,self.p)
        for kwargs,status in [({'max_expansions':1},'budget_exhausted'),({'timeout_s':1e-12},'timeout')]:
            result=planner.plan((0,0,0),(.75,0,0),**kwargs)
            self.assertEqual(result['status'],status)
            self.assertFalse(result['path'])

    def test_navigation_cli_rejects_bad_requests_without_launch(self):
        from simulation.webots.run_mecanum import run
        for kwargs in ({'start':(0,0,0)}, {'start':(0,0,0),'goal':(0,0,math.nan)}, {'timeout':0}, {'lidar':True}):
            with self.assertRaises(ValueError): run(**kwargs)

    def test_planner_simplification_obeys_deadline(self):
        planner=Planner(self.layout,self.p)
        self.assertIsNone(planner.simplify([(0,0,0),(.1,0,0)],deadline=0))

    def test_planner_estimate_tracks_configured_limits(self):
        # The bound must come from the planner's own limits, not a fixed 0.12 m/s.
        race=dict(self.p,max_linear_m_s=1.,max_yaw_rad_s=2.)
        slow=Planner(self.layout,self.p,linear_limit=.12,yaw_limit=.5)
        fast=Planner(self.layout,race,linear_limit=.9,yaw_limit=1.9)
        goal=(1.,0.,0.)
        self.assertAlmostEqual(slow.estimate((0,0,0),goal),1/.12)
        self.assertAlmostEqual(fast.estimate((0,0,0),goal),1/.9)
        turn=(0.,0.,math.pi/2)
        self.assertAlmostEqual(slow.estimate((0,0,0),turn),math.pi/2/.5)
        self.assertAlmostEqual(fast.estimate((0,0,0),turn),math.pi/2/1.9)
        # Taking the larger of translation and rotation keeps the bound admissible.
        self.assertAlmostEqual(fast.estimate((0,0,0),(1.,0.,math.pi/2)),1/.9)
        # A requested limit above the chassis maximum is capped, not trusted.
        capped=Planner(self.layout,race,linear_limit=9.,yaw_limit=9.)
        self.assertAlmostEqual(capped.estimate((0,0,0),goal),1/1.)

    def test_planner_disconnected_map_returns_no_path(self):
        # Independent analytic test map: a solid wall splits a bounded square.
        class WallMap:
            def check_robot_pose(self,x,y,yaw,*,length,width):
                hx=(abs(math.cos(yaw))*length+abs(math.sin(yaw))*width)/2
                hy=(abs(math.sin(yaw))*length+abs(math.cos(yaw))*width)/2
                return {'allowed': abs(x)+hx < .4 and abs(y)+hy < .4 and abs(x)-hx > .02}
        p=dict(self.p,length_m=.1,width_m=.1)
        result=Planner(WallMap(),p,resolution=.1,headings=4).plan((-.2,0,0),(.2,0,0))
        self.assertEqual(result['status'],'no_path')
        self.assertFalse(result['path'])

    def test_planner_does_not_cache_stale_obstacles(self):
        from simulation.webots.arena.layout import Obstacle
        planner=Planner(self.layout,self.p)
        start, goal=(0,0,0),(.5,0,0)
        self.assertEqual(planner.plan(start,goal)['status'],'ok')
        self.layout.obstacles=(Obstacle(0,.5,0,.025,.1,42),)
        self.assertEqual(planner.plan(start,goal)['status'],'invalid_goal')

    def test_combined_mapping_and_uniform_saturation(self):
        p=dict(self.p,max_wheel_rad_s=3)
        rates=inverse(.12,.08,.4,p)
        self.assertAlmostEqual(max(map(abs,rates)),3)
        actual=forward(rates,p)
        self.assertAlmostEqual(actual[0]/.12,actual[1]/.08)
        self.assertAlmostEqual(actual[1]/.08,actual[2]/.4)

    def test_invalid_numbers_rejected(self):
        for value in [math.nan,math.inf,-math.inf]:
            with self.assertRaises(ValueError): inverse(value,0,0,self.p)
            with self.assertRaises(ValueError): forward([0,0,0,value],self.p)
        with self.assertRaises(ValueError): forward([0,0],self.p)

    def test_exact_arc_and_body_frame(self):
        # 1 m forward and pi/2 rotation in one constant-twist interval.
        x,y,a=integrate((0,0,0),(1,0,math.pi/2))
        self.assertAlmostEqual(x,2/math.pi)
        self.assertAlmostEqual(y,2/math.pi)
        self.assertAlmostEqual(a,math.pi/2)
        x,y,_=integrate((0,0,math.pi/2),(1,0,0))
        self.assertAlmostEqual(x,0)
        self.assertAlmostEqual(y,1)

    def test_swept_guard_cannot_tunnel(self):
        # Both endpoints on grey; path crosses a yellow block.
        pose=(-.85,.425,0)
        end,why=guarded_step(self.layout,pose,(.85,0,0),self.p)
        self.assertEqual(end,pose)
        self.assertTrue(any(v.startswith('forbidden:') for v in why))

    def test_obstacle_and_edge_guard(self):
        for pose,delta,reason in [((.85,.45,math.pi/2),(.3,0,0),'collision:obstacle_00'),((.9,0,0),(.3,0,0),'outside_field')]:
            end,why=guarded_step(self.layout,pose,delta,self.p)
            self.assertEqual(end,pose)
            self.assertTrue(any(v.startswith(reason) for v in why))

    def test_entire_corridor_path_and_yaw_clearance(self):
        end,why=guarded_step(self.layout,(0,-.8,math.pi/2),(1.6,0,0),self.p)
        self.assertFalse(why)
        self.assertAlmostEqual(end[1],.8)
        # 280x260 at 45 degrees projects to 382mm, still under 400mm.
        self.assertTrue(self.layout.check_robot_pose(0,.425,math.pi/4,length=.28,width=.26)['allowed'])
        # 300x300 at 45 degrees cannot fit.
        self.assertFalse(self.layout.check_robot_pose(0,.425,math.pi/4,length=.3,width=.3)['allowed'])

    def test_envelope_and_invalid_config(self):
        for key,value in [('width_m',.31),('wheel_radius_m',.09),('track_m',.25),('height_m',.04),('wheel_radius_m',float('nan'))]:
            bad=copy.deepcopy(self.config); bad['params'][key]=value
            with tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'robot.json'; path.write_text(json.dumps(bad),encoding='utf-8')
                with self.assertRaises(ValueError): load_robot(path)

    def test_generated_world_is_separate_self_contained(self):
        with tempfile.TemporaryDirectory() as folder:
            paths,scene_hash,world_hash=generate(folder)
            text=paths['world'].read_text(encoding='utf-8')
            self.assertEqual(text.count('RotationalMotor {'),4)
            self.assertEqual(text.count('PositionSensor {'),4)
            self.assertIn('controller "mecanum_supervisor"',text)
            self.assertNotIn('controller "arena_supervisor"',text)
            self.assertNotIn('EXTERNPROTO',text)
            self.assertEqual(text.count('{'),text.count('}'))
            self.assertIn('size 0.28 0.26 0.12',text)
            self.assertEqual(len(scene_hash),64)
            self.assertEqual(len(world_hash),64)

    def test_handling_lidar_probe_builds_handling_world_and_rejects_task_modes(self):
        from simulation.webots.run_mecanum import run
        for kwargs in ({'handling':True,'handling_lidar_probe':True},
                       {'handling_lidar_probe':True,'lidar':True},
                       {'handling_lidar_probe':True,'task_seed':7},
                       {'handling_lidar_probe':True,'raw_turntable':{'period_s':8.}}):
            with self.assertRaises(ValueError): run(**kwargs)
        with tempfile.TemporaryDirectory() as folder:
            paths,_,_=generate(folder,handling=True)
            scene=json.loads(paths['scene'].read_text(encoding='utf-8'))
            semantic=json.loads(paths['map'].read_text(encoding='utf-8'))
            self.assertIn('handling',scene)
            self.assertIn('handling_model',semantic)

    def test_handling_lidar_probe_never_moves(self):
        import importlib.util
        import sys
        import types
        from unittest.mock import patch
        path=Path('simulation/webots/controllers/mecanum_supervisor/mecanum_supervisor.py')
        spec=importlib.util.spec_from_file_location('tested_mecanum_probe_controller',path)
        module=importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,{'controller':types.SimpleNamespace(Supervisor=object)}):
            spec.loader.exec_module(module)

        class FakeRig:
            def __init__(self,folder,params):
                self.p=params
                self.scene={'navigation_lidar':{'translation_m':[.155,0.,.09]}}
                self.layout=types.SimpleNamespace(half=1.25)
                self.run_dir=folder
                self.s=types.SimpleNamespace(getTime=lambda:self.time)
                self.lidar=types.SimpleNamespace(disable=lambda:None)
                self.lidar_rear=types.SimpleNamespace(disable=lambda:None)
                self.time=0.; self.pose=(1.04,1.04,0.); self.blocked=[]; self.commands=[]
            def reset(self,pose,name): self.pose=pose; self.trial=name
            def command(self,*velocity): self.commands.append(velocity or (0.,0.,0.))
            def tick(self): self.time+=.032

        class FakeMap:
            def __init__(self,**kwargs): self.frames=0; self.fault=None

        class FakeCoverage:
            def __init__(self,**kwargs): self.frames=0
            def permits(self,*args): return {'allowed':True,'reason':'observed_sweep'}

        with tempfile.TemporaryDirectory() as folder:
            rig=FakeRig(Path(folder),self.p)
            def observe(fake_rig,memory):
                memory.frames+=1
                fake_rig.coverage.frames+=1
                return True
            with patch.object(module,'ScanMap',FakeMap), patch.object(module,'Coverage',FakeCoverage), \
                    patch.object(module,'enable_scan',lambda fake_rig:None), patch.object(module,'read_scan',observe):
                result=module.run_handling_lidar_probe(rig)
            self.assertTrue(result['ok'])
            self.assertEqual(result['status'],'sweep_observed')
            self.assertEqual(result['scan_frames'],8)
            self.assertEqual(result['displacement_after_gate_m'],0.)
            self.assertTrue(all(command==(0.,0.,0.) for command in rig.commands))

    def test_chassis_and_rotors_share_kinematic_mode(self):
        text=car_node(self.config)
        self.assertNotIn('physics Physics',text)
        self.assertNotIn('mass 0.1',text)
        for name in ('FL','FR','RL','RR'):
            self.assertIn('endPoint DEF ROTOR_'+name+' Solid',text)
        self.assertEqual(text.count('HingeJoint {'),4)
        self.assertEqual(text.count('geometry Sphere'),32)
        # Derive from config instead of hard-coding "50": the generator emits
        # floats (50.0) and a literal here broke on a formatting change.
        limit = self.p['wheel_acceleration_rad_s2']
        self.assertEqual(text.count(f'maxTorque {limit} acceleration {limit}'), 4)

    def test_attachment_monitor_rejects_detachment_and_tilt(self):
        # Import the actual controller with only its Webots binding stubbed.
        import importlib.util
        import sys
        import types
        from unittest.mock import patch
        path=Path('simulation/webots/controllers/mecanum_supervisor/mecanum_supervisor.py')
        spec=importlib.util.spec_from_file_location('tested_mecanum_controller',path)
        module=importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,{'controller':types.SimpleNamespace(Supervisor=object)}):
            spec.loader.exec_module(module)
        rig=module.Rig.__new__(module.Rig)
        rig.p=self.p; rig.base=object(); rig.attachment_checks=0
        rig.max_wheel_center_error_m=rig.max_axle_error=0.
        rig.attachment_failure=None
        matrices=[]
        for sx,sy in ((1,1),(1,-1),(-1,1),(-1,-1)):
            matrices.append([1,0,0,sx*.1,0,1,0,sy*.11,0,0,1,.04,0,0,0,1])
        rig.rotors=[types.SimpleNamespace(getPose=lambda base,m=m:m) for m in matrices]
        rig.check_attachments()
        self.assertEqual(rig.attachment_checks,4)
        matrices[0][3]+=.01
        with self.assertRaises(RuntimeError): rig.check_attachments()
        self.assertIsNotNone(rig.attachment_failure)
        matrices[0][3]-=.01; matrices[0][5]=.99
        with self.assertRaises(RuntimeError): rig.check_attachments()

if __name__=='__main__': unittest.main()
