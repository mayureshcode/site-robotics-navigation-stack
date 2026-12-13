import math
import pytest
from niihan_bringup.deployment_guard import FaultLatch, fresh, sample_valid, cap_increase, approach_margin, pose_continuous

def test_boot_fault_and_reset_no_cached_motion():
    f=FaultLatch()
    assert not f.permits(1,.9,True,True)
    assert not f.reset(1,False,True,True)
    assert not f.reset(1,True,False,True)
    assert not f.reset(1,True,True,False)
    assert f.reset(1,True,True,True)
    assert not f.permits(1.1,1,True,True)
    assert not f.permits(1.1,1.05,True,False)
    assert f.permits(1.1,1.05,True,True)
    assert not f.permits(1.2,1.15,False,True)
    assert not f.permits(1.3,1.25,True,True)
    assert f.reset(2,True,True,True)
    assert not f.permits(2.1,1.99,True,True)

def test_freshness_and_duplicate_samples():
    assert fresh(1,.9,.2)
    assert not fresh(1,1.1,.2)
    assert not fresh(1,-math.inf,.2)
    assert sample_valid(1,.9,1.01,.2)
    assert not sample_valid(1,1,1.01,.2)
    assert not sample_valid(1,.9,1.3,.2)

def test_acceleration_never_delays_protective_reduction():
    assert cap_increase(0,.3,.5,.02)==pytest.approx(.01)
    assert cap_increase(.2,.035,.5,.02)==.035
    assert cap_increase(.2,0,.5,.02)==0
    assert cap_increase(.2,-.1,.5,.02)==0
    assert cap_increase(0,.3,.5,10)==pytest.approx(.025)

def test_braking_margin_and_pose_jump():
    assert approach_margin(.45,.05,.3,.5,.5)==pytest.approx(.74)
    with pytest.raises(ValueError): approach_margin(.45,.05,.3,.5,0)
    assert pose_continuous((0,0,3.13),(.01,.01,-3.13),.1,.2,.2)
    assert not pose_continuous((0,0,0),(2,0,0),.1,.2,.2)


def test_grid_fingerprint_matches_ros_float32_and_binds_data_geometry():
    import numpy as np
    from niihan_bringup.deployment_guard import grid_fingerprint
    a=grid_fingerprint("map",2,2,.1,(0.,0.,0.),[-1,0,0,100])
    b=grid_fingerprint("map",2,2,float(np.float32(.1)),(0.,0.,0.),np.array([[-1,0],[0,100]]))
    assert a==b
    assert a!=grid_fingerprint("map",2,2,.1,(1.,0.,0.),[-1,0,0,100])
    assert a!=grid_fingerprint("map",2,2,.1,(0.,0.,0.),[-1,0,100,100])
    with pytest.raises(ValueError):grid_fingerprint("map",2,2,.1,(0.,0.,0.),[0,0,0,200])
