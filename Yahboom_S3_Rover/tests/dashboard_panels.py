"""Read-only panel checks, no ROS node, GPIO or network client."""
from pathlib import Path
import os, sys, tempfile, unittest, time, json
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
