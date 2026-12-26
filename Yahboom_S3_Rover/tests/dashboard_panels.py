"""Read-only panel checks, no ROS node, GPIO or network client."""
from pathlib import Path
import os, sys, tempfile, unittest, time, json, math
from types import SimpleNamespace as NS
from unittest.mock import patch
tmp=tempfile.TemporaryDirectory()
root=Path(tmp.name)
os.environ.update(CHAIN_PATH=str(root/'test.jsonl'),LOG_DIR=str(root))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'stage3/final'))
import web_bridge as w

class Panels(unittest.TestCase):
    def setUp(self):
        w.adapter=w.DashboardControl(w.DryBus(),w.offline)
        w.mode='sim-offline'
        w.bridge=w.Bridge()
    def test_encoder_window(self):
        m=NS(linear_acceleration=NS(x=-1,y=2),angular_velocity=NS(x=3,y=-4),
             linear_acceleration_covariance=[-1],angular_velocity_covariance=[-1],orientation_covariance=[0])
        with patch.object(w.time,'monotonic',return_value=1) as clock:
            w.bridge.on_wheels(m)
            self.assertIsNone(w.bridge.wheels())
            m.orientation_covariance=[-1]
            w.bridge.on_wheels(m)
            w.bridge.on_wheels(m)
            self.assertEqual(w.current()['encoder_200ms'],[-2,4,6,-8])
            clock.return_value=1.21
            self.assertIsNone(w.current()['encoder_200ms'])
    def test_external_car(self):
        w.adapter=None
        w.mode='agent'
        for code,name,active in [(517,'OBSTACLE',False),(768,'READY',True),(523,'FEEDBACK',False)]:
            w.bridge.on_car(NS(data=code))
            m=w.current()
            self.assertEqual((m['reason'],m['active'],m['four']),(name,active,True))
    def scan(self,values,at=1.,step=math.pi/180):
        with patch.object(w.time,"monotonic",return_value=at):
            w.bridge.on_scan(NS(angle_min=-math.pi,angle_increment=step,range_min=.05,
                                range_max=12.,ranges=values))
        return w.bridge.latest["scan"]

    def test_isolated_points_and_near_returns(self):
        points=[0.]*361
        points[9:12]=[2.,7.,2.03]
        points[30:33]=[.05,.5,.20]
        points[50:53]=[float("inf"),float("nan"),13.]
        scan=self.scan(points)
        view=w.scan_view(scan)
        self.assertEqual(view["isolated"],[10])
        self.assertEqual((view["nearest"],view["valid"]),(.05,6))
        self.assertEqual(view["ranges"][9:12],[2.,7.,2.03])
        self.assertNotIn("isolated",scan)
        self.assertNotIn("_received",view)
        self.assertNotIn(10,w.scan_view(self.scan(points,1.2),scan)["isolated"])
        self.assertIn(10,w.scan_view(self.scan(points,1.7),scan)["isolated"])
        self.assertIn(10,w.scan_view(self.scan(points,1.2,-math.pi/180),scan)["isolated"])

    def test_scan_seam_and_partial_fov(self):
        for n in (360,361):
            points=[0.]*n
            points[-1]=points[1]=3.
            self.assertEqual(w.scan_view(self.scan(points))["isolated"],[])
            self.assertEqual(w.scan_view(self.scan(points,step=.005))["isolated"],[1,n-1])
        points=[0.]*361
        points[0]=points[-1]=2.
        self.assertEqual(w.scan_view(self.scan(points))["isolated"],[0,360])
        self.assertIsNone(w.scan_view(self.scan([]))["nearest"])

    def test_partial_coverage_and_start(self):
        values=[2.]*361
        values[120:150]=[0.]*30
        view=w.scan_view(self.scan(values))
        self.assertEqual(view["missing"],[-60])
        self.assertEqual(view["valid"],331)
        pos=NS(x=3.,y=-1.)
        od=NS(pose=NS(pose=NS(position=pos,orientation=NS(z=0.,w=1.)),covariance=[0.]))
        w.bridge.on_odom(od)
        self.assertAlmostEqual(w.bridge.latest["pose"]["x"],.8)
        self.assertAlmostEqual(w.bridge.latest["pose"]["y"],.8)
        pos.x+=.5
        w.bridge.on_odom(od)
        self.assertAlmostEqual(w.bridge.latest["pose"]["theta"],math.pi/2)
        self.assertAlmostEqual(w.bridge.latest["pose"]["x"],.8)
        self.assertAlmostEqual(w.bridge.latest["pose"]["y"],1.3)
        pos.y+=.2
        w.bridge.on_odom(od)
        self.assertAlmostEqual(w.bridge.latest["pose"]["x"],.6)
        self.assertAlmostEqual(w.bridge.latest["pose"]["y"],1.3)

    def test_raw_clockwise_and_projected_hits(self):
        m=NS(header=NS(frame_id="laser_frame"), angle_min=-math.pi,
             angle_increment=math.pi/180, range_min=.05,range_max=12.,ranges=[2.]*361)
        m.ranges[90]=.15
        m.ranges[120:150]=[0.]*30
        with patch.object(w,"SCAN_TOPIC","/scan"):
            w.bridge.on_scan(m)
        actual=w.scan_view(w.bridge.latest["scan"])
        self.assertEqual(actual["missing"],[30])
        self.assertEqual(actual["ranges"][270],.15)
        self.assertNotIn(270,actual["isolated"])
        self.assertEqual(m.ranges[90],.15)
        with patch.object(w,"SCAN_TOPIC","/mapping_scan"):
            w.bridge.on_scan(m)
        self.assertEqual(w.bridge.latest["scan"]["ranges"][90],.15)
        w.bridge.on_hits(NS(data="[[0.8,0.95,0.15]]"))
        self.assertEqual(w.bridge.latest["survey_hits"],[[.8,.95,.15]])

    def test_odom_fallback_does_not_reset_start(self):
        def od(x,y):
            return NS(pose=NS(pose=NS(position=NS(x=x,y=y),
                      orientation=NS(z=0.,w=1.)),covariance=[.12]))
        with patch.object(w.time,"monotonic",return_value=10) as clock:
            w.bridge.on_amcl(od(1.2,.93))
            w.bridge.on_odom(od(3.,4.))
            clock.return_value=11.1
            w.bridge.on_odom(od(3.08,4.))
            pose=w.bridge.latest["pose"]
            self.assertAlmostEqual(pose["x"],1.28)
            self.assertAlmostEqual(pose["y"],.93)
            self.assertEqual(pose["src"],"odom")

    def test_new_session_clears_old_pose_and_overlay(self):
        def grid(session, value):
            return NS(header=NS(stamp=NS(sec=session,nanosec=1)),data=[value]*4,
                info=NS(map_load_time=NS(sec=session,nanosec=0),width=2,height=2,resolution=.05,
                        origin=NS(position=NS(x=0.,y=0.))))
        w.bridge.on_map(grid(1,0))
        w.bridge.places=[{"name":"old"}]
        w.bridge.odom_anchor=(1.,2.,0.)
        w.bridge.latest.update(pose={"x":1.2},survey_hits=[[1.,2.,.1]])
        w.bridge.on_map(grid(2,-1))
        self.assertEqual(w.bridge.latest["map"]["session"],"2:0")
        self.assertTrue(w.bridge.latest["map"]["waiting"])
        self.assertFalse(w.bridge.latest["map"]["places"])
        self.assertNotIn("pose",w.bridge.latest)
        self.assertNotIn("survey_hits",w.bridge.latest)
        self.assertIsNone(w.bridge.odom_anchor)

    def test_map_and_pose(self):
        grid=NS(header=NS(stamp=NS(sec=1,nanosec=2)),data=[0,100,-1,30,0,0],
                info=NS(width=3,height=2,resolution=.1,origin=NS(position=NS(x=-2,y=3),orientation=NS(z=1,w=0))))
        w.bridge.on_map(grid)
        self.assertAlmostEqual(w.bridge.latest['map']['yaw'],3.14159265)
        pose=NS(pose=NS(pose=grid.info.origin,covariance=[.12]))
        w.bridge.on_amcl(pose)
        w.bridge.on_odom(pose)
        self.assertEqual(w.bridge.latest['pose']['src'],'amcl')
        w.bridge.amcl_at-=2
        w.bridge.on_odom(pose)
        self.assertEqual(w.bridge.latest['pose']['src'],'odom')
    def test_vision_and_evidence(self):
        folder=root/'images'
        folder.mkdir(exist_ok=True)
        (folder/'a.jpg').write_bytes(b'\xff\xd8fixture\xff\xd9')
        (root/'outside.jpg').write_bytes(b'not shared')
        with patch.dict(os.environ,ROVER_EVIDENCE_DIR=str(folder)):
            self.assertIsNone(w.approved_image('../outside.jpg'))
            c=w.socketio.test_client(w.app)
            try:
                c.get_received()
                w.bridge.on_vision(NS(data=json.dumps(dict(type='exec',image_path='a.jpg',answer='图像回答',yolo=['杯子'],consistent=True))))
                result=next(m['args'][0] for m in c.get_received() if m['name']=='plan_event')
                self.assertEqual(result['type'],'vision')
                with w.app.test_client().get(result['image_url']) as response:
                    self.assertEqual(response.data,(folder/'a.jpg').read_bytes())
                self.assertFalse(w.adapter.bus.frames)
            finally: c.disconnect()
    def test_dashboard_entry(self):
        http=w.app.test_client()
        for path in ['/','/dashboard.html','/console.html']:
            r=http.get(path)
            self.assertEqual(r.status_code,200)
            for key in ('mapPanel','camPanel','vlmBox','hBrain','hMid','hStem','gateLog','tl','cards'):
                self.assertIn('id="'+key+'"',r.text)
            self.assertIn('panel_bridge.js',r.text)
        with http.get('/panel_bridge.js') as response:
            self.assertEqual(response.status_code,200)
        self.assertEqual(http.post('/propose',json={'text':'左移 150 毫秒'}).status_code,403)

if __name__=='__main__': unittest.main(verbosity=2)
