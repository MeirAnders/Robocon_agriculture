import unittest
from types import SimpleNamespace as NS
import numpy as np
from extrinsic import rot, rpy, robust_fit, residual, solve, scan_points, cloud_points, in_root


class TestBoard(unittest.TestCase):
    def setUp(self):
        self.R = rot(np.deg2rad([2.,10.,-4.]))
        self.t = np.array([.06,-.015,.4])
        self.guess = (rot(np.deg2rad([0,8,-2])),np.array([.07,0,.39]))
        self.rng = np.random.default_rng(125)

    def board(self, yaw, pitch, distance, noise=0):
        n = rot(np.deg2rad([0,pitch,yaw]))[:,0]
        d = distance*n[0]
        a = np.deg2rad(np.linspace(-10,10,40))
        u = np.stack([np.cos(a),np.sin(a),np.zeros_like(a)],axis=1)
        p = u*(d/(u@n)+self.rng.normal(0,noise,len(a)))[:,None]
        return self.R.T@n,d-self.t@n,p

    def test_rotation(self):
        np.testing.assert_allclose(rot(rpy(self.R)),self.R,atol=1e-9)

    def test_rigid_internal_tf(self):
        tr=NS(rotation=NS(x=-.5,y=.5,z=-.5,w=.5),translation=NS(x=0,y=0,z=0))
        np.testing.assert_allclose(in_root(tr,np.array([[0.,0.,1.]])),[[1.,0.,0.]])

    def test_solve(self):
        obs = [self.board(y,p,d,.001) for y in [-25,0,25] for p in [-20,0,20] for d in [.8,1.25]]
        R,t = solve(self.guess,obs)
        np.testing.assert_allclose(t,self.t,atol=.002)
        np.testing.assert_allclose(R,self.R,atol=.002)
        err,_ = residual((R,t),self.board(14,-13,1.03))
        self.assertLess(np.max(abs(err)),.002)

    def test_reject_vertical_only(self):
        with self.assertRaises(ValueError):
            solve(self.guess,[self.board(y,0,1) for y in range(-25,26,5)])

    def test_fit_plate(self):
        points = self.rng.uniform(-.15,.15,(500,3))
        points[:,0]=.85
        points[10,0]=.9
        n,d,_ = robust_fit(points,300,.024,.015)
        np.testing.assert_allclose(n,[1.,0,0],atol=1e-9)
        self.assertAlmostEqual(d,.85)

    def test_laser(self):
        a=np.deg2rad(np.arange(-20,21,.5))
        m=NS(ranges=1/np.cos(a),angle_min=a[0],angle_increment=np.deg2rad(.5),range_min=.05,range_max=9.)
        points=scan_points(m)
        np.testing.assert_allclose(points[:,0],1.)

    def test_cloud(self):
        a=np.zeros((480,640,4),dtype='<f4')
        a[:,:,2]=.85
        m=NS(height=480,width=640,row_step=640*16,point_step=16,is_bigendian=False,
             data=a.tobytes(),fields=[NS(name=k,datatype=7,offset=i*4) for i,k in enumerate('xyz')])
        p=cloud_points(m)
        np.testing.assert_allclose(p[:,2],.85)
        m.height=1
        m.header=NS(frame_id='camera_depth_optical_frame')
        m.width=480*640
        m.row_step=m.width*16
        np.testing.assert_allclose(cloud_points(m)[:,2],.85)
        m.header.frame_id='camera_link'
        with self.assertRaises(ValueError):
            cloud_points(m)


if __name__=='__main__':
    unittest.main()
